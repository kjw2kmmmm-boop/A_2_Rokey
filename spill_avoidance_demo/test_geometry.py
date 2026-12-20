import unittest
from geometry import clearance, pad, union, cloud_points, validated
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
            self.assertFalse(cfg[LAYER]['footprint_clearing_enabled'])
            self.assertNotIn(LAYER,p[n][n]['ros__parameters']['plugins'])
        self.assertEqual(len(rviz_params({'Visualization Manager':{'Displays':[]}})['Visualization Manager']['Displays']),5)

if __name__=='__main__': unittest.main()
