"""Offline checks for capture configuration and telemetry, no ROS installation."""
import copy
import math
from pathlib import Path
import sys
import tempfile
import unittest
import yaml

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
sys.path.insert(0,str(ROOT/'src/solvent'))

from solvent.nav.patrol_capture_status import PatrolCaptureState
from capture_model import parse_snapshot, should_sample, points_from_config
from configure import nav_params, rviz_params, generate_presets, VIEWS


class StatusTests(unittest.TestCase):
    def setUp(self):
        self.state=PatrolCaptureState([('North_1',3.1,4.5,90.),
                                      ('North_2',4.8,4.5,90.)])

    def test_actual_reached(self):
        self.state.begin()
        self.state.attempt(0,1)
        self.state.reached(0,(3.2,4.5,math.radians(83)))
        p=self.state.snapshot()['points'][0]
        self.assertEqual(p['status'],'reached')
        self.assertAlmostEqual(p['position_error_m'],.1)
        self.assertAlmostEqual(p['yaw_error_deg'],7)
        self.assertIsNone(self.state.active_index)

    def test_retry_skip_and_terminal(self):
        self.state.begin()
        self.state.attempt(0,1)
        self.state.retry(0,'timeout')
        self.state.attempt(0,2)
        self.state.skipped(0,'failed')
        self.state.attempt(1,1)
        self.state.reached(1,(4.8,4.5,math.pi/2))
        self.state.finish('finished_with_skips')
        snap=parse_snapshot(self.state.snapshot(),'map')
        self.assertEqual(snap['phase'],'finished_with_skips')
        self.assertEqual([p['status'] for p in snap['points']],['skipped','reached'])

    def test_interrupt_not_success(self):
        self.state.begin()
        self.state.attempt(0,1)
        self.state.finish('interrupted','Ctrl+C')
        self.assertEqual(self.state.snapshot()['points'][0]['status'],'aborted')
        self.assertEqual(self.state.snapshot()['points'][1]['status'],'pending')

    def test_snapshot_validation(self):
        snap=self.state.snapshot()
        self.assertEqual(parse_snapshot(snap,'map'),snap)
        with self.assertRaises(ValueError):
            parse_snapshot(snap,'odom')
        bad=copy.deepcopy(snap)
        bad['points'][0]['x_m']=float('nan')
        with self.assertRaises(ValueError):
            parse_snapshot(bad,'map')

    def test_sampling(self):
        self.assertTrue(should_sample(None,(1.,1.),.02))
        self.assertFalse(should_sample((1.,1.),(1.01,1.),.02))
        self.assertTrue(should_sample((1.,1.),(1.03,1.),.02))
        self.assertFalse(should_sample(None,(float('nan'),1.),.02))

    def test_six_points(self):
        rows=yaml.safe_load((ROOT/'src/solvent/config/patrol_points.yaml').read_text())['points']
        p=points_from_config(rows)
        self.assertEqual([x['name'] for x in p],
                         ['North_1','North_2','North_3','South_3','South_2','South_1'])
        self.assertTrue(all(x['status']=='pending' for x in p))


class ConfigTests(unittest.TestCase):
    def setUp(self):
        self.nav=yaml.safe_load((ROOT/'src/solvent/config/ridgeback_nav2_spill_test.yaml').read_text())
        self.rviz=yaml.safe_load((ROOT/'rviz/ridgeback_navigation.rviz').read_text())

    def test_nav_isolated(self):
        old=copy.deepcopy(self.nav)
        p=nav_params(self.nav,(1.,6.,0.),.15,'navigation',.2)
        self.assertEqual(old,self.nav)
        self.assertEqual(p['amcl']['ros__parameters']['initial_pose']['x'],1.)
        ctl=p['controller_server']['ros__parameters']['FollowPath']
        orig=old['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(ctl['critics'],orig['critics'])
        self.assertEqual(ctl['plugin'],orig['plugin'])
        self.assertTrue(ctl['publish_trajectories'])
        for key in ('local_costmap','global_costmap','planner_server','behavior_server'):
            self.assertEqual(p[key],old[key])

    def test_slam_no_amcl_override(self):
        p=nav_params(self.nav,(1.,6.,0.),.15,'slam',.2)
        self.assertEqual(p['amcl'],self.nav['amcl'])

    def test_presets(self):
        def enabled(p):
            result={}
            def visit(d):
                t=d.get('Topic',{}).get('Value')
                if t:
                    result[t]=d.get('Enabled')
                for c in d.get('Displays',[]):
                    visit(c)
            for d in p['Visualization Manager']['Displays']:
                visit(d)
            return result
        old=copy.deepcopy(self.rviz)
        for view in VIEWS:
            p=rviz_params(self.rviz,view)
            use=enabled(p)
            self.assertTrue(use['/map'])
            self.assertEqual(use['/particle_cloud'],view=='amcl')
            self.assertEqual(use['/marker'],view=='planner')
            self.assertEqual(use['/patrol_capture/waypoints'],view=='patrol')
            self.assertEqual(use['/patrol_capture/actual_path'],view in ('slam','patrol'))
            self.assertEqual(p['Visualization Manager']['Global Options']['Fixed Frame'],'map')
        self.assertEqual(self.rviz,old)

    def test_checked_in_presets_match_generator(self):
        with tempfile.TemporaryDirectory() as d:
            dest=Path(d)
            generate_presets(ROOT,dest)
            self.assertEqual(sorted(p.stem for p in dest.glob('*.rviz')),sorted(VIEWS))
            for view in VIEWS:
                self.assertEqual((dest/f'{view}.rviz').read_bytes(),
                                 (HERE/'rviz'/f'{view}.rviz').read_bytes())


if __name__=='__main__':
    unittest.main()
