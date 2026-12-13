"""Offline tests for V3 pure checks and dock transactions (no USD/Isaac)."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch,Mock
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
P=ROOT/'overlay/isaac_sim/scripts/phase1_b_cleaning.py'
if not P.exists(): P=ROOT/'isaac_sim/scripts/phase1_b_cleaning.py'

class MountedTests(unittest.TestCase):
    def setUp(self):
        demo=types.ModuleType('clean_floor_demo'); demo.CleanFloorDemo=type('Demo',(),{})
        plan=types.ModuleType('clean_floor_plan'); common=types.ModuleType('isaac_common')
        common.articulation_utils=Mock(); common.physics_utils=Mock(); common.usd_utils=Mock()
        spec=importlib.util.spec_from_file_location('v3_clean',P); self.m=importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,{'clean_floor_demo':demo,'clean_floor_plan':plan,'isaac_common':common}): spec.loader.exec_module(self.m)
    def test_pose_translation(self):
        a=np.eye(4); b=a.copy(); b[0,3]=.03
        self.assertAlmostEqual(self.m.pose_error(a,b)[0],.03)
        with self.assertRaises(RuntimeError): self.m.require_near(a,b,'dock')
    def test_pose_rotation(self):
        a=np.eye(4); b=a.copy(); b[:2,:2]=[[0,-1],[1,0]]
        self.assertAlmostEqual(self.m.pose_error(a,b)[1],np.pi/2)
        with self.assertRaises(RuntimeError): self.m.require_near(a,b,'dock')
    def test_nonfinite(self):
        a=np.eye(4); a[0,3]=np.nan
        with self.assertRaises(ValueError): self.m.pose_error(a,np.eye(4))
    def test_plan_uses_dynamic_region_and_start(self):
        plan=types.SimpleNamespace(duration_sec=40.)
        self.m.p.plan_cleaning=Mock(return_value=plan);self.m.p.clearance_report=Mock(return_value={'deck_clearance_m':.01,'floor_clearance_m':.01,'holster_penetration_m':0.});self.m.p.hose_report=Mock(return_value={'min_clearance_m':.01,'tautness':.8})
        model=object();params=object();q=np.zeros(6)
        self.assertIs(self.m.plan_job(model,params,q),plan)
        self.m.p.plan_cleaning.assert_called_once_with(model,params,start_q=q)
    def test_plan_rejects_collision(self):
        self.m.p.plan_cleaning=Mock(return_value=types.SimpleNamespace(duration_sec=40.));self.m.p.clearance_report=Mock(return_value={'deck_clearance_m':-.1,'floor_clearance_m':0.,'holster_penetration_m':0.})
        with self.assertRaises(RuntimeError): self.m.plan_job(None,None,None)
    def test_plan_rejects_hose(self):
        self.m.p.plan_cleaning=Mock(return_value=types.SimpleNamespace(duration_sec=40.));self.m.p.clearance_report=Mock(return_value={'deck_clearance_m':.1,'floor_clearance_m':.1,'holster_penetration_m':0.});self.m.p.hose_report=Mock(return_value={'min_clearance_m':.01,'tautness':1.1})
        with self.assertRaises(RuntimeError): self.m.plan_job(None,None,None)
    def test_plan_timeout_budget(self):
        self.m.p.plan_cleaning=Mock(return_value=types.SimpleNamespace(duration_sec=136.))
        with self.assertRaises(RuntimeError): self.m.plan_job(None,None,None)
    def test_attach_rolls_back_dock_if_grasp_fails(self):
        b=object.__new__(self.m.CleaningBackend); m=Mock(); b.m=m;b.base=np.eye(4);m.initial_rest=np.eye(4);m.tool_actual.return_value=np.eye(4);m.model.link_frames.return_value=[np.eye(4)]*7;m.docked.return_value=True;m.grasp.attach.side_effect=RuntimeError('joint failed');m.attached=False
        self.m.actual_body_pose=Mock(return_value=np.eye(4));self.m.phys.set_joint_enabled.return_value=True
        with self.assertRaises(RuntimeError): b._attach(np.zeros(6))
        self.assertEqual([call.args[-1] for call in self.m.phys.set_joint_enabled.call_args_list],[False,True]);self.assertFalse(m.attached)
    def test_detach_refuses_bad_dock(self):
        b=object.__new__(self.m.CleaningBackend); m=Mock(); b.m=m;b.base=np.eye(4);m.initial_rest=np.eye(4);a=np.eye(4);a[1,3]=.2;m.tool_actual.return_value=a
        with self.assertRaises(RuntimeError): b._detach()
        m._dock.assert_not_called();m.grasp.release.assert_not_called()
