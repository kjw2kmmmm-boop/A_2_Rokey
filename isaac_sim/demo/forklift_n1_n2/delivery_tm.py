"""Reserve two exclusive zones on the real TM book for the one-step rehearsal."""
import json
import os
from pathlib import Path
from time import monotonic

import rclpy
from rclpy.signals import SignalHandlerOptions
from solvent.task_manager.reservations import Resource, ResourceKind, ReservationConflictError
from solvent.task_manager.task_manager_core import ForkliftCommand
from solvent.task_manager.task_manager_node import TaskManagerNode

DIRECTORY = Path(__file__).resolve().parent
STATE_PREFIX = f"staged_n1_{os.environ.get('ROS_DOMAIN_ID', '0')}"
LEASE = DIRECTORY / f'{STATE_PREFIX}_lease.json'
OBS = DIRECTORY / f'{STATE_PREFIX}_geometry.json' 
ZONE_NAMES = {'N_1': ('main_aisle','n1_turn','n1_dock','a_turn','a_dock'),
              'N_2': ('main_aisle','a_turn','n2_turn','n2_dock','b_turn','b_dock')}


class RehearsalTM(TaskManagerNode):
    def __init__(self):
        self.reserved = None
        self.route_zones = {}
        super().__init__()

    def _tick_core(self, now):
        super()._tick_core(now)
        if self.core.controller.state.name != 'RUNNING':
            return
        book = self.core.controller._reservations
        for owner, zones in tuple(self.route_zones.items()):
            if any(key.command_id == owner for key in self.core.jobs):
                continue
            # 코어의 정상 종료 확인이 끝난 뒤에만 시연에서 추가한 구역을 반환한다.
            if book.snapshot().get(Resource(ResourceKind.ROBOT, 'lift')) == owner:
                continue
            book.release(owner, zones)
            del self.route_zones[owner]
            print('TM_ZONE_RELEASED', owner, [zone.name for zone in zones], flush=True)


    def _send(self, command):
        if isinstance(command, ForkliftCommand):
            step = command.step
            allowed = {'N_1': ('drive','align_pickup','insert_forks','lift'),
                       'A': ('drive','align_dropoff','lower','withdraw_forks')}
            tank = step.command.task_id
            allowed['N_2'] = allowed['N_1']
            allowed['B'] = allowed['A']
            if (tank not in ZONE_NAMES or step.action not in allowed.get(step.target, ())
                    or (tank == 'N_2' and step.target not in ('N_2','B'))
                    or (tank == 'N_1' and step.target not in ('N_1','A'))):
                return False
            if self.reserved == step.step_key:
                return super()._send(command)
            if self.reserved is None and step.action != 'drive':
                return False
            try:
                observation = json.loads(OBS.read_text())
                if not 0 <= monotonic() - observation['receipt'] <= 0.5:
                    return False
                if step.action == 'drive' and not (observation['tank'] == tank and observation['straight_clear'] and observation['turn_clear']):
                    return False
            except (OSError, ValueError, KeyError, TypeError):
                return False
            book = self.core.controller._reservations
            owner = step.command.command_id
            if book.snapshot().get(Resource(ResourceKind.ROBOT, 'lift')) != owner:
                return False
            zones = tuple(Resource(ResourceKind.ZONE, name) for name in ZONE_NAMES[tank])
            try:
                book.claim(owner, zones)
            except ReservationConflictError:
                return False
            if any(book.snapshot().get(zone) != owner for zone in zones):
                return False
            self.route_zones[owner] = zones
            record = {'run':step.step_key.run_id, 'tank':step.step_key.task_id,
                      'step':step.step_key.command_id, 'owner':owner,
                      'pid':os.getpid(), 'zones':[zone.name for zone in zones]}
            temp = LEASE.with_suffix('.tmp')
            temp.write_text(json.dumps(record))
            temp.replace(LEASE)
            self.reserved = step.step_key
            print('TM_ZONE_RESERVED', record, flush=True)
        return super()._send(command)


if __name__ == '__main__':
    LEASE.unlink(missing_ok=True)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RehearsalTM()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_safely()
        LEASE.unlink(missing_ok=True)
        node.destroy_node()
        rclpy.try_shutdown()
