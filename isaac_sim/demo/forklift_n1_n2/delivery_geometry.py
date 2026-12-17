"""Rehearsal-only live geometric checks for the first N_1 drive."""
import json
import math
import os
import numpy as np
from itertools import product
from pathlib import Path
from time import monotonic

from pxr import Usd, UsdGeom, UsdPhysics
from isaac_sim.scripts.transfer_gate import TransferProof
from forklift_cycle import (
    DOCK_ABORT_LATERAL_M, DOCK_GATE_MARGIN_M, DOCK_MAX_SPEED,
    DOCK_AISLE_CENTER_Y_M, TURN_TOLERANCE_DEG,
)

WORK = Path(__file__).resolve().parent
STATE_PREFIX = f"staged_n1_{os.environ.get('ROS_DOMAIN_ID', '0')}"
# The existing pivot aborts after 0.28 m of measured axle shift.
PIVOT_LIMIT_M = 0.28
BODY_CLEARANCE_M = 0.10
EAST_WALL_CLEARANCE_M = 0.01
IBC_STRAIGHT_CLEARANCE_M = 0.05
MASTER_CLEARANCE_M = 0.05
LOADED_TURN_OFFSET_M = 0.20
JUNCTION_TURN_OFFSET_M = -0.20
LOADED_TURN_Y_M = DOCK_AISLE_CENTER_Y_M - LOADED_TURN_OFFSET_M


class StagedGeometry:
    def __init__(self, stage, forklift, now, target_x):
        self.stage, self.forklift, self.now = stage, forklift, now
        self.target_x = target_x
        self.tank = 'N_1'
        self.destination_sign = 1.
        self.lower_start = None
        self.dx = 0.0
        self.phase = 'centered_start'
        self.turn_origin = None
        self.command = None
        self.fixed_sweep = None
        self.last = 0.0
        self.stop_y = None
        self.blocker = None
        from verified_departure import VerifiedDeparture
        self.departures = {
            site: VerifiedDeparture(path, BODY_CLEARANCE_M)
            for site in ('A', 'B')
            if (path := WORK / f'verified-{site}-trajectory.json').is_file()
        }
        self.departure_station = 'A'
        self.departure_phase = 'turn_one'

    def _bounds(self, loaded=False):
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [
            UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy,
        ])
        lift = self.stage.GetPrimAtPath('/World/Forklift')
        spans = [cache.ComputeWorldBound(lift.GetChild(name)).ComputeAlignedRange()
                 for name in ('body', 'lift')]
        if loaded:
            spans.append(cache.ComputeWorldBound(self.stage.GetPrimAtPath(('/World/IBC/Storage/North_' + self.tank[-1]))).ComputeAlignedRange())
        if any(span.IsEmpty() for span in spans):
            raise ValueError('차체 또는 포크 경계를 관측할 수 없습니다')
        lo = [min(span.GetMin()[i] for span in spans) for i in range(3)]
        hi = [max(span.GetMax()[i] for span in spans) for i in range(3)]
        return cache, lo, hi

    @staticmethod
    def _obstacle_clearance(path, clearance):
        if path.startswith('/World/Walls/East/'):
            return EAST_WALL_CLEARANCE_M
        if path == '/ridgeback':
            return MASTER_CLEARANCE_M
        if '/SwingFill/' in path:
            return 0.0
        if path.startswith('/World/IBC/Storage/'):
            return IBC_STRAIGHT_CLEARANCE_M
        return clearance

    def _check(self, cache, box, allowed_contact=None, clearance=0.0):
        lo, hi = box
        for p in self.stage.Traverse():
            path = str(p.GetPath())
            if (path.startswith('/World/Forklift') or path == '/World/Floor/Slab'
                    or (allowed_contact and path.startswith(allowed_contact + '/'))):
                continue
            is_master = path == '/ridgeback'
            if not is_master and (not p.HasAPI(UsdPhysics.CollisionAPI)
                                   or not UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get()):
                continue
            span = cache.ComputeWorldBound(p).ComputeAlignedRange()
            if span.IsEmpty():
                if is_master:
                    return '마스터 점유 미확인'
                continue
            horizontal = self._obstacle_clearance(path, clearance) if clearance else 0.0
            pad = (horizontal, horizontal, 0.0)
            if all(span.GetMin()[i] <= hi[i]+pad[i] and span.GetMax()[i] >= lo[i]-pad[i]
                   for i in range(3)):
                return path
        return None

    def _turn_box(self, points, x, y, lo, hi, degrees=90):
        # Bound between angular samples by the maximum corner arc displacement.
        count = 180
        margin = PIVOT_LIMIT_M + DOCK_GATE_MARGIN_M + max(
            math.hypot(*point) for point in points) * math.pi / (4*count)
        rotated = []
        for i in range(count+1):
            t = i*math.radians(degrees)/count
            c, s = math.cos(t), math.sin(t)
            rotated.extend((a*c-b*s, a*s+b*c) for a,b in points)
        return ([x+min(a for a,b in rotated)-margin, y+min(b for a,b in rotated)-margin, lo[2]],
                [x+max(a for a,b in rotated)+margin, y+max(b for a,b in rotated)+margin, hi[2]])

    def sample(self):
        axle, forward, _ = self.forklift.cycle._snapshot()
        cache, lo, hi = self._bounds()
        for path in ('/ridgeback/mop','/ridgeback/wet_extractor'):
            p = self.stage.GetPrimAtPath(path)
            if not p or not p.IsLoaded() or cache.ComputeWorldBound(p).ComputeAlignedRange().IsEmpty():
                raise ValueError(f'도구 외곽 미확인: {path}')
        if self.phase in ('loaded_retreat','loaded_aisle','a_dock','a_lower','a_withdraw'):
            from forklift_cycle import DOCK_AXLE_TO_PALLET_M, DOCK_ABORT_HEADING_DEG
            loaded = self.phase != 'a_withdraw' and not (self.phase == 'a_lower' and self.forklift._landed is not None)
            if loaded:
                if self.phase == 'a_lower' and self.lower_start is not None:
                    start_xy, start_z, start_lift, floor_z = self.lower_start
                    relative = self.forklift._relative()
                    lift_z = self.forklift.cycle._measurements()['lift_position_m']
                    expected_z = max(floor_z, start_z + lift_z - start_lift)
                    if (not np.isfinite(relative).all() or not math.isfinite(lift_z)
                            or np.linalg.norm(relative[:2] - start_xy) > 0.10
                            or abs(relative[2] - expected_z) > 0.05):
                        return False, False, f'{self.tank} 하강 중 위치·높이 추종 미확인'
                elif self.forklift._load() != self.tank:
                    return False, False, f'{self.tank} 적재 관측 단절'
            x,y = map(float, axle)
            dx = dy = 0.
            if self.phase == 'loaded_retreat':
                dy = LOADED_TURN_Y_M-y
            elif self.phase == 'a_withdraw':
                dy = DOCK_AISLE_CENTER_Y_M-y
            elif self.phase == 'loaded_aisle':
                dx = self.a_x+JUNCTION_TURN_OFFSET_M-x
                dy = DOCK_AISLE_CENTER_Y_M-y
            elif self.phase == 'a_dock':
                dx = self.a_x-x
                dy = self.a_y-self.destination_sign*DOCK_AXLE_TO_PALLET_M-y
            expected = (0. if self.phase == 'loaded_aisle' else
                        (1. if self.phase == 'loaded_retreat' else self.destination_sign) * math.pi/2)
            measured = math.atan2(forward[1],forward[0])
            if abs(math.degrees(math.atan2(math.sin(expected-measured),
                                           math.cos(expected-measured)))) > DOCK_ABORT_HEADING_DEG:
                return False, False, '적재 경로 방향 오차'
            vehicle_pad = DOCK_ABORT_LATERAL_M + DOCK_GATE_MARGIN_M
            tank_path = '/World/IBC/Storage/North_' + self.tank[-1]
            components = [
                ('차체', '/World/Forklift/body', BODY_CLEARANCE_M,
                 tank_path if loaded else None),
                ('포크', '/World/Forklift/lift', vehicle_pad, tank_path),
            ]
            if loaded:
                components.append(('IBC', tank_path, IBC_STRAIGHT_CLEARANCE_M, tank_path))
            for label, path, pad, allowed_contact in components:
                span = cache.ComputeWorldBound(
                    self.stage.GetPrimAtPath(path)).ComputeAlignedRange()
                if span.IsEmpty():
                    return False, False, f'{label} 경계 미확인'
                low, high = span.GetMin(), span.GetMax()
                sweep = ([low[0]+min(dx,0), low[1]+min(dy,0), low[2]],
                         [high[0]+max(dx,0), high[1]+max(dy,0), high[2]])
                hit = self._check(cache, sweep, allowed_contact=allowed_contact, clearance=pad)
                if hit:
                    return False, False, f'{label} → {hit}'
            return True, True, None
        if self.phase == 'loaded_turn':
            if self.forklift._load() != self.tank or math.dist(axle,self.turn_origin) > PIVOT_LIMIT_M:
                return False, False, '적재 또는 회전축 허용 범위 상실'
            hit = self._check_loaded_turn(cache)
            return hit is None, hit is None, hit
        if self.phase == 'n2_depart':
            x, y = map(float, axle)
            if (self.forklift.observe()['motion'] != 1
                    or abs(y - DOCK_AISLE_CENTER_Y_M) > DOCK_ABORT_LATERAL_M):
                return False, False, 'A 포크 인출 뒤 정지 또는 정렬 미확인'
            departure = self.departures.get(self.departure_station)
            if departure is None or self.forklift._load() is not None or not departure.aligned(axle, forward):
                return False, False, '빈 차 출발 실측 시작 범위 이탈'
            active = departure.transform(axle, forward)
            hit = next((blocker for phase in active if
                        (blocker := self._check_loaded_turn(cache, sweep=departure.sweep(phase, active)))),
                       None)
            return hit is None, hit is None, hit
        if self.phase == 'n2_verified_departure':
            departure = self.departures[self.departure_station]
            boxes = []
            for name in ('body', 'lift'):
                part = self.stage.GetPrimAtPath(f'/World/Forklift/{name}')
                box = cache.ComputeWorldBound(part).ComputeAlignedRange()
                if box.IsEmpty():
                    return False, False, f'N_2 {name} 외곽 관측 없음'
                boxes.append([list(box.GetMin()), list(box.GetMax())])
            if (self.forklift._load() is not None
                    or not departure.contains(self.departure_phase, axle, forward, np.asarray(boxes))):
                return False, False, 'N_2 차체·포크 실측 범위 이탈'
            hit = self._check_loaded_turn(cache, sweep=departure.sweep(self.departure_phase))
            return hit is None, hit is None, hit
        if self.phase == 'n2_aisle':
            shift = self.target_x - float(axle[0])
            pad = DOCK_ABORT_LATERAL_M + DOCK_GATE_MARGIN_M
            if abs(math.degrees(math.atan2(forward[1], -forward[0]))) > TURN_TOLERANCE_DEG:
                return False, False, 'N_2 통로 방향 미확인'
            hit = self._check(cache, ([lo[0]+min(0.,shift)-pad,lo[1]-pad,lo[2]],
                                      [hi[0]+max(0.,shift)+pad,hi[1]+pad,hi[2]]))
            return hit is None, hit is None, hit
        if self.phase == 'centered_start':
            if (abs(float(axle[0])-self.target_x) > DOCK_ABORT_LATERAL_M
                    or abs(math.degrees(math.atan2(forward[0],forward[1]))) > TURN_TOLERANCE_DEG
                    or self.forklift.observe()['motion'] != 1):
                return False, False, 'N_1 중심선 또는 차체 정지 미확인'
            hit = self._check(cache, (lo,hi))
            return hit is None, hit is None, hit
        if self.phase in ('align_pickup', 'insert_forks', 'lift'):
            from forklift_cycle import DOCK_AXLE_TO_PALLET_M, DOCK_ABORT_HEADING_DEG
            _, heading, pallet = self.forklift.cycle._snapshot()
            if abs(math.degrees(math.atan2(heading[0], heading[1]))) > DOCK_ABORT_HEADING_DEG:
                return False, False, 'N_1 도킹 방향 허용 범위 초과'
            target = '/World/IBC/Storage/North_' + self.tank[-1] + '/Base'
            shift = (max(0.0, float(pallet[1])-DOCK_AXLE_TO_PALLET_M-float(axle[1]))
                     if self.phase == 'insert_forks' else 0.0)
            pad = DOCK_GATE_MARGIN_M
            # Keep the low forks and tall vehicle body separate. The intended
            # fork/pallet intersection is handled by the existing dock lane gate.
            def collider_spans(path):
                root = self.stage.GetPrimAtPath(path)
                return [(str(prim.GetPath()), cache.ComputeWorldBound(prim).ComputeAlignedRange())
                        for prim in Usd.PrimRange(root)
                        if prim.HasAPI(UsdPhysics.CollisionAPI)
                        and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()]

            body_spans = collider_spans('/World/Forklift/body')
            fork_spans = collider_spans('/World/Forklift/lift')
            if not body_spans or not fork_spans or any(
                    span.IsEmpty() for path, span in body_spans + fork_spans):
                return False, False, '차체 또는 포크 충돌체 미확인'

            def envelope(span, rise=0.0):
                low, high = span.GetMin(), span.GetMax()
                return ([low[0], low[1], low[2]],
                        [high[0], high[1]+shift, high[2]+rise])

            hit = None
            for path, span in body_spans:
                obstacle = self._check(cache, envelope(span), clearance=BODY_CLEARANCE_M)
                if obstacle:
                    hit = f'{path} -> {obstacle}'
                    break
            if hit is None:
                for path, span in fork_spans:
                    # The fork is expected to contact only the selected base/pallet;
                    # unrelated IBC geometry and valve colliders remain obstacles.
                    obstacle = self._check(cache, envelope(
                        span, .2 if self.phase == 'lift' else 0.0), allowed_contact=target, clearance=0.20)
                    if obstacle:
                        hit = f'{path} -> {obstacle}'
                        break
            return hit is None, hit is None, hit
        if self.phase == 'turn':
            if self.turn_origin is None or math.dist(axle, self.turn_origin) > PIVOT_LIMIT_M:
                return False, False, '회전축 이동 한도 초과'
            hit = self._check_loaded_turn(cache, sweep=self.fixed_sweep)
            return hit is None, hit is None, hit
        yaw = math.atan2(forward[1],forward[0])
        if abs(math.degrees(yaw)) > TURN_TOLERANCE_DEG:
            return False, False, '통로에서 전륜 정렬이 필요합니다'
        x, y = map(float, axle)
        # Bound intermediate poses for this straight, low-speed docking-controller run.
        pad = DOCK_ABORT_LATERAL_M + DOCK_GATE_MARGIN_M
        shift = self.target_x-x
        straight = ([min(lo[0], lo[0]+shift)-pad,lo[1]-pad,lo[2]],
                    [max(hi[0], hi[0]+shift)+pad,hi[1]+pad,hi[2]])
        hit = self._check(cache, straight)
        points = [(a-x,b-y) for a,b in product((lo[0],hi[0]),(lo[1],hi[1]))]
        turn = self._turn_box(points,self.target_x,DOCK_AISLE_CENTER_Y_M,lo,hi)
        turn_hit = self._check(cache,turn)
        return hit is None, turn_hit is None, hit or turn_hit

    def publish(self):
        try:
            straight, turn, blocker = self.sample()
        except (ValueError, RuntimeError, AttributeError) as error:
            straight, turn, blocker = False, False, str(error)
        result = {'tank': self.tank, 'receipt':monotonic(),'straight_clear':straight,'turn_clear':turn,
                  'blocker':blocker,'simulation_stamp':self.now()}
        temp = WORK / f'{STATE_PREFIX}_geometry.tmp'
        temp.write_text(json.dumps(result))
        temp.replace(WORK / f'{STATE_PREFIX}_geometry.json')
        if blocker != self.blocker:
            print('N1_GEOMETRY',result,flush=True)
        self.blocker = blocker
        return straight and turn

    def proof(self, key):
        if self.command is None or key[0] != self.command['run_id'] or (key[1], key[3:5], key[5]) not in ((0,('N_1','N_1'),None),(0,('N_1','N_1'),'A'),(1,('N_2','N_2'),None),(1,('N_2','N_2'),'B')):
            return None
        try:
            lease=json.loads((WORK / f'{STATE_PREFIX}_lease.json').read_text())
            os.kill(lease['pid'],0)
        except (OSError, ValueError, KeyError, TypeError):
            return None
        if ((lease['run'],lease['tank'],lease['step']) !=
                (self.command['run_id'],self.command['task_id'],self.command['command_id'])):
            return None
        zones = ({'main_aisle','n1_turn','n1_dock','a_turn','a_dock'} if self.tank == 'N_1'
                 else {'main_aisle','a_turn','n2_turn','n2_dock','b_turn','b_dock'})
        if set(lease['zones']) != zones:
            return None
        return TransferProof(
            key,self.now(),self.publish(),True)

    def stopped_turn(self, degrees=90):
        axle, forward, _ = self.forklift.cycle._snapshot()
        cache,lo,hi = self._bounds()
        self.fixed_sweep = self.turn_sweep(cache, axle, degrees, False)
        hit = self._check_loaded_turn(cache, sweep=self.fixed_sweep)
        print('N1_STOPPED_TURN_CHECK',list(axle),hit,flush=True)
        if hit:
            raise ValueError(f'회전 금지: {hit}')
        self.turn_origin=tuple(axle)
        self.phase='turn'

    def _check_loaded_turn(self, cache, *, sweep=None):
        lows, highs, margins = self.loaded_sweep if sweep is None else sweep
        largest_margin = max(float(margins.max()), MASTER_CLEARANCE_M, EAST_WALL_CLEARANCE_M,
                             IBC_STRAIGHT_CLEARANCE_M)
        sweep_low = lows.min(axis=0) - [largest_margin, largest_margin, 0.]
        sweep_high = highs.max(axis=0) + [largest_margin, largest_margin, 0.]
        for prim in self.stage.Traverse():
            path = str(prim.GetPath())
            if (path.startswith('/World/Forklift') or (sweep is None and path.startswith('/World/IBC/Storage/North_' + self.tank[-1] + '/'))
                    or path == '/World/Floor/Slab'):
                continue
            if path != '/ridgeback' and (not prim.HasAPI(UsdPhysics.CollisionAPI)
                    or not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()):
                continue
            box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if box.IsEmpty():
                continue
            obstacle_low = np.asarray(box.GetMin())
            obstacle_high = np.asarray(box.GetMax())
            if np.any(sweep_low > obstacle_high) or np.any(sweep_high < obstacle_low):
                continue
            clearance = margins
            if (path == '/ridgeback' or '/SwingFill/' in path
                    or path.startswith(('/World/IBC/Storage/', '/World/Walls/East/'))):
                clearance = np.full_like(margins, self._obstacle_clearance(path, 0.0))
            padding = np.column_stack((clearance, clearance, np.zeros(len(margins))))
            if np.any(np.all((lows-padding <= obstacle_high)
                             & (highs+padding >= obstacle_low), axis=1)):
                return path
        return None

    def begin_loaded_turn(self, degrees):
        if self.forklift._load() != self.tank:
            raise ValueError('회전 전 N_1 적재 미확인')
        axle, _, _ = self.forklift.cycle._snapshot()
        cache, _, _ = self._bounds(True)
        self.loaded_sweep = self.turn_sweep(cache, axle, degrees, True)
        self.turn_origin = tuple(axle)
        self.phase = 'loaded_turn'
        return self.publish()

    def turn_sweep(self, cache, axle, degrees, loaded):
        x, y = map(float, axle)
        low, high, margins = [], [], []
        count = 90
        tank_path = '/World/IBC/Storage/North_' + self.tank[-1]
        parts = ['/World/Forklift/body', '/World/Forklift/lift']
        if loaded:
            parts.extend(tank_path + suffix for suffix in ('/Base', '/TopHandle', '/BottomHandle'))
        for part in parts:
            prim = self.stage.GetPrimAtPath(part)
            span = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if span.IsEmpty():
                raise ValueError(f'회전 외곽 미확인: {part}')
            a,b = span.GetMin(),span.GetMax()
            corners = [(px-x,py-y) for px,py in product((a[0],b[0]),(a[1],b[1]))]
            radius = max(math.hypot(*point) for point in corners)
            pad = PIVOT_LIMIT_M + radius*abs(math.radians(degrees))/(2*count)
            clearance = 0.20 if part == '/World/Forklift/lift' else BODY_CLEARANCE_M
            for i in range(count+1):
                theta = i*math.radians(degrees)/count
                cos, sin = math.cos(theta), math.sin(theta)
                rotated = [(x+px*cos-py*sin,y+px*sin+py*cos) for px,py in corners]
                margins.append(clearance)
                low.append([min(q[0] for q in rotated)-pad,min(q[1] for q in rotated)-pad,a[2]])
                high.append([max(q[0] for q in rotated)+pad,max(q[1] for q in rotated)+pad,b[2]])
        return np.array(low), np.array(high), np.array(margins)
