import math
import unittest
from pathlib import Path
import yaml
from fourwheel_control import Drive, RADIUS, TRACK, WHEEL_LIMIT, COMMON_BIAS
from configure import nav_params
from play_config import patrol_command, resolve_domain, PHYSICAL_CMD_TOPIC

class Tests(unittest.TestCase):
    def turn(self, sign):
        d=Drive()
        for _ in range(480):
            out=d.step(0.,0.,sign*.04,sign*.04,1/120)
        return d,out
    def test_pivot_mirror_and_common_bias(self):
        l,a=self.turn(1);r,b=self.turn(-1)
        self.assertAlmostEqual(a[0],b[1])
        self.assertAlmostEqual(a[1],b[0])
        self.assertEqual(a[:2],a[2:])
        self.assertAlmostEqual(sum(a)*RADIUS/4,COMMON_BIAS)
        self.assertAlmostEqual(sum(b)*RADIUS/4,COMMON_BIAS)
    def test_zero_and_no_lateral(self):
        d,_=self.turn(1)
        self.assertEqual(d.step(0.,0.,0.,0.,1/120),[0.]*4)
        self.assertEqual(d.step(.03,.02,.04,0.,1/120),[0.]*4)
        self.assertEqual(d.step(float('nan'),0.,0.,0.,1/120),[0.]*4)
    def test_straight_forward_reverse(self):
        for sign in (-1,1):
            d=Drive()
            for _ in range(240):out=d.step(sign*.05,0.,0.,0.,1/120)
            self.assertTrue(all(math.isclose(x,sign*.05/RADIUS) for x in out))
    def test_cap_and_reverse(self):
        d=Drive()
        for sign in (1,-1):
            for _ in range(500):
                a=d.step(.05,0.,sign*.04,-sign*.2,1/120)
                self.assertLessEqual(max(map(abs,a)),WHEEL_LIMIT+1e-10)
        self.assertEqual(d.common,0.)
    def test_nav_params_and_original_preserved(self):
        path=Path(__file__).resolve().parents[1]/'src/solvent/config/ridgeback_nav2_spill_test.yaml'
        original=yaml.safe_load(path.read_text())
        p=nav_params(original,(1.,6.,0.),.15,'navigation',.2,four_wheel=True)
        f=p['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual((f['min_vel_y'],f['max_vel_y'],f['vy_samples']),(0.,0.,1))
        self.assertEqual((f['max_vel_x'],f['max_vel_theta']),(.05,.04))
        self.assertEqual(p['velocity_smoother']['ros__parameters']['max_velocity'],[.05,0.,.04])
        self.assertEqual(p['amcl']['ros__parameters']['robot_model_type'],'nav2_amcl::DifferentialMotionModel')
        self.assertEqual(original['controller_server']['ros__parameters']['FollowPath']['max_vel_y'],.2)
        self.assertEqual(p['controller_server']['ros__parameters']['general_goal_checker'],original['controller_server']['ros__parameters']['general_goal_checker'])
        self.assertEqual(p['global_costmap'],original['global_costmap'])
        self.assertEqual(p['collision_monitor']['ros__parameters']['cmd_vel_out_topic'], PHYSICAL_CMD_TOPIC)
        self.assertEqual(original['collision_monitor']['ros__parameters']['cmd_vel_out_topic'],'cmd_vel')
    def test_isolated_domain(self):
        self.assertEqual(resolve_domain(True),93)
        self.assertEqual(resolve_domain(False),108)
        self.assertEqual(resolve_domain(True,94),94)
        with self.assertRaises(ValueError):resolve_domain(True,102)
    def test_patrol_six_and_timeout(self):
        c=patrol_command(Path('/repo'),'navigation',four_wheel=True)
        self.assertEqual(c[c.index('--limit')+1],'6')
        self.assertEqual(c[c.index('--timeout')+1],'600')
        self.assertEqual(c[c.index('--spin-timeout')+1],'180')
    def test_scene_no_flat_ground_or_absolute_path(self):
        scene=Path(__file__).resolve().parents[1]/'isaac_sim/scenes/ridgeback_m0609_patrol_4wheel.usda'
        s=scene.read_text()
        self.assertIn('@./ridgeback_m0609_navigation.usda@',s)
        self.assertNotIn('/home/',s)
        self.assertNotIn('V0600PreviewGround',s)
        self.assertIn('physics:dynamicFriction = 0.1375',s)
        self.assertIn('over "m0609_rg2_d455" (active = false)',s)
        for w in ('front_left','front_right','rear_left','rear_right'):
            self.assertIn(f'def PhysicsRevoluteJoint "{w}_wheel_joint"',s)
            self.assertIn(f'def PhysicsPrismaticJoint "{w}_v0547_suspension_joint"',s)
if __name__=='__main__':unittest.main(verbosity=2)
