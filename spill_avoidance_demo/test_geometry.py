import unittest
import math
from geometry import (clearance, pad, union, cloud_points, validated,
                      bypass_candidates, visible_marking, box_probe_points, transform_points)
from configure import nav_params, rviz_params, LAYER

class TestGeometry(unittest.TestCase):
    def test_crossing(self):
        b=(6.3,4.1,6.7,4.6)
        self.assertEqual(clearance([(3.1,4.5),(8.2,4.5)],[b]),0)
        self.assertGreater(clearance([(3.1,4.5),(5,2.8),(7.8,2.8),(8.2,4.5)],
                                     [pad(b,.1)]),.705)
    def test_union(self):
        self.assertEqual(union((0,0,1,1),(.2,-1,.8,2)),(0,-1,1,2))
    def test_cloud(self):
        pts=list(cloud_points([(0,0,.1,.1)]))
        self.assertEqual(len(pts),25)
        self.assertEqual(pts[0],(0,0,.15))
        self.assertEqual(pts[-1],(.1,.1,.15))
    def test_bypass_south_corridor(self):
        boxes=[pad((6.3,3.8,6.7,4.8),.1)]
        candidates=bypass_candidates((3.8,4.5),(8.2,4.5),boxes,.705)
        self.assertEqual(len(candidates),4)
        self.assertTrue(any(all(y<3.0 for x,y in path) for path in candidates))
        for path in candidates:
            self.assertGreater(clearance(path,boxes),.705)

    def test_bypass_reverse_and_vertical(self):
        boxes=[(2,2,3,3)]
        self.assertTrue(all(p[0][0]>p[1][0] for p in
                            bypass_candidates((5,2.5),(0,2.5),boxes,.705)))
        self.assertTrue(all(p[0][1]<p[1][1] for p in
                            bypass_candidates((2.5,0),(2.5,5),boxes,.705)))

    def test_rolling_window_visibility(self):
        self.assertTrue(visible_marking([None,None]))
        self.assertFalse(visible_marking([None,0,200]))
        self.assertTrue(visible_marking([None,254,200]))

    def test_probe_points_inside_box(self):
        points=box_probe_points((0,0,1,2))
        self.assertIn((.5,1),points)
        self.assertTrue(all(0<x<1 and 0<y<2 for x,y in points))

    def test_cloud_frame_roundtrip_and_rolling_origin(self):
        # Same stopped-robot geometry as the supplied run: the spill is visible
        # but map (0,0) is outside a 6m robot-centred rolling window.
        rx,ry=3.8,4.5
        origin=(rx-3,ry-3)
        def inside(point):
            return all(lo<=value<lo+6 for lo,value in zip(origin,point))
        self.assertFalse(inside((0,0)))
        self.assertTrue(inside((rx,ry)))
        bounds=(6.15835,3.70044,6.79557,4.91894)
        points=list(cloud_points([bounds]))
        self.assertTrue(all(inside(p[:2]) for p in points))
        # Include a nonzero robot heading and height; converting back must
        # preserve every CCTV map point rather than move/shrink the spill.
        theta=0.6
        c,si=math.cos(theta),math.sin(theta)
        q=(0,0,math.sin(theta/2),math.cos(theta/2))
        inverse=(0,0,-q[2],q[3])
        tr=(rx,ry,.2)
        inv_tr=(-c*rx-si*ry,si*rx-c*ry,-tr[2])
        robot=list(transform_points(points,inv_tr,inverse))
        recovered=list(transform_points(robot,tr,q))
        self.assertEqual(len(recovered),len(points))
        self.assertLess(max(math.dist(a,b) for a,b in zip(recovered,points)),1e-9)

    def test_cloud_tf_full_rotation_and_invalid(self):
        q=(math.sin(math.pi/4),0,0,math.cos(math.pi/4))
        p=list(transform_points([(0,1,0)],(1,2,3),q))[0]
        self.assertLess(math.dist(p,(1,2,4)),1e-9)
        with self.assertRaises(ValueError):
            list(transform_points([(1,2,3)],(0,0,0),(0,0,0,0)))

    def test_invalid(self):
        with self.assertRaises(ValueError): validated((0,0,0,1))

class TestConfig(unittest.TestCase):
    def test_layer_order_and_no_mutation(self):
        p={'amcl':{'ros__parameters':{}},'bt_navigator':{'ros__parameters':{}},
          'controller_server':{'ros__parameters':{'FollowPath':{}}},
          'velocity_smoother':{'ros__parameters':{'max_velocity':[.2,.2,.4],'min_velocity':[-.2,-.2,-.4]}}}
        for n in ('global_costmap','local_costmap'):
            p[n]={n:{'ros__parameters':{'plugins':['static_layer','obstacle_layer','inflation_layer']}}}
        out=nav_params(p,(1,6,0),.15)
        for n in ('global_costmap','local_costmap'):
            cfg=out[n][n]['ros__parameters']
            self.assertEqual(cfg['plugins'][-2:], [LAYER,'inflation_layer'])
            self.assertFalse(cfg[LAYER]['spill']['clearing'])
            self.assertTrue(cfg[LAYER]['spill']['marking'])
            self.assertEqual(cfg[LAYER]['spill']['sensor_frame'],'base_link')
            self.assertEqual(cfg[LAYER]['combination_method'],1 if n=='local_costmap' else 2)
            self.assertFalse(cfg[LAYER]['footprint_clearing_enabled'])
            self.assertNotIn(LAYER,p[n][n]['ros__parameters']['plugins'])
        self.assertEqual(len(rviz_params({'Visualization Manager':{'Displays':[]}})['Visualization Manager']['Displays']),5)

    def test_comparison_modes_keep_same_regular_navigation(self):
        p={'amcl':{'ros__parameters':{}},'bt_navigator':{'ros__parameters':{}},
          'controller_server':{'ros__parameters':{'FollowPath':{}}},
          'velocity_smoother':{'ros__parameters':{'max_velocity':[.2,.2,.4],
                                                   'min_velocity':[-.2,-.2,-.4]}}}
        for n in ('global_costmap','local_costmap'):
            p[n]={n:{'ros__parameters':{'plugins':['static_layer','obstacle_layer','inflation_layer'],
                                        'obstacle_layer':{'observation_sources':'scan'}}}}
        avoidance=nav_params(p,(1,6,0),.15,'avoidance')
        baseline=nav_params(p,(1,6,0),.15,'baseline')
        self.assertEqual(nav_params(avoidance,(1,6,0),.15,'baseline'),baseline)
        for n in ('global_costmap','local_costmap'):
            a=avoidance[n][n]['ros__parameters']
            b=baseline[n][n]['ros__parameters']
            self.assertNotIn(LAYER,b)
            self.assertNotIn(LAYER,b['plugins'])
            a['plugins'].remove(LAYER)
            a.pop(LAYER)
        self.assertEqual(avoidance,baseline)
        self.assertEqual(p['global_costmap']['global_costmap']['ros__parameters']['plugins'],
                         ['static_layer','obstacle_layer','inflation_layer'])

    def test_baseline_rviz_no_virtual_obstacle_or_detour(self):
        src={'Visualization Manager':{'Displays':[]}}
        displays=rviz_params(src,'baseline')['Visualization Manager']['Displays']
        topics={d['Topic']['Value'] for d in displays}
        self.assertEqual(topics,{'/spill_demo/before','/spill_demo/actual','/spill_demo/markers'})
        self.assertEqual(src['Visualization Manager']['Displays'],[])

    def test_unknown_mode_rejected(self):
        with self.assertRaises(ValueError): nav_params({},(1,6,0),.15,'wrong')
        with self.assertRaises(ValueError): rviz_params({},'wrong')

if __name__=='__main__': unittest.main()
