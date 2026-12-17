"""Regression tests for the shared body geometry."""
import math
from types import SimpleNamespace as NS
from solvent.nav.rectangular_footprint import (
    BODY_HALF_M, clear_boxes, clear_costmap, clear_disks, detour_waypoints,
)
from solvent.nav.spill_geometry import Disk


def grid_with_cell(x,y):
    r = .025
    origin = NS(position=NS(x=-2.,y=-2.),orientation=NS(x=0.,y=0.,z=0.,w=1.))
    data = [0]*(160*160)
    data[int((y+2)/r)*160+int((x+2)/r)] = 254
    return NS(metadata=NS(resolution=r,size_x=160,size_y=160,origin=origin),data=data)


def test_rectangle_passes_beside_obstacle_inside_old_disk():
    p = (0.,0.,0.)
    assert clear_costmap(grid_with_cell(0.,.55),p,p)
    assert not clear_costmap(grid_with_cell(0.,.55),p,(0.,0.,math.pi/2),padding=.10)


def test_swept_rectangle_rejects_intermediate_collision():
    assert not clear_costmap(grid_with_cell(0.,0.),(-1.,0.,0.),(1.,0.,0.))
    boxes = ((.57,.02,.62,.06),)
    assert clear_boxes((0.,0.,0.),(0.,0.,0.),boxes)
    assert not clear_boxes((0.,0.,0.),(0.,0.,math.pi/2),boxes)


def test_spill_margin_is_separate():
    p = (0.,0.,0.)
    assert clear_disks(p,p,(Disk(0.,.62,.10),),BODY_HALF_M,.10)
    assert not clear_disks(p,p,(Disk(0.,.55,.10),),BODY_HALF_M,.10)


def test_detour_can_avoid_direct_path():
    p,q = (-2.,0.,0.),(2.,0.,0.)
    boxes = ((-.2,-.25,.2,.25),)
    assert not clear_boxes(p,q,boxes)
    assert any(all(clear_boxes(a,b,boxes) for a,b in zip((p,*route),(*route,q)))
               for route in detour_waypoints(p,q,boxes))
