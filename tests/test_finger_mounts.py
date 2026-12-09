"""Measured mounting geometry and installed phases in the supported workflow."""
from pathlib import Path
import math
import sys
import unittest
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/co-optimization'), str(ROOT/'src/analysis')]
from optimizer import MechanismOptimizer
from workspace_sweep import sweep_workspace

class FingerMountTests(unittest.TestCase):
    def test_mounts_retain_motor_holes_and_individual_root_offsets(self):
        expected={'index':(0,0),'middle':(50,6),'ring':(0,2),'little':(50,-3)}
        motor_world={}
        for finger,(rear,forward) in expected.items():
            fit=MechanismOptimizer(finger,3)
            mount=next(a for a in fit.source['exoskeleton_attachments'] if a['id']=='dorsal_input_mount')
            self.assertEqual(mount['placement_reference']['finger_root_forward_offset_mm'],forward)
            self.assertEqual(mount['placement_reference']['motor_mount_rearward_offset_mm'],rear)
            dx=fit.ad*math.cos(fit.tilt);dy=fit.ad*math.sin(fit.tilt)
            self.assertAlmostEqual(dx,16.84881073214355+rear+forward,places=8)
            self.assertAlmostEqual(dy,12.721404046425228,places=8)
            self.assertEqual(fit.mount,7)
            motor_world[finger]=forward-dx
        self.assertAlmostEqual(motor_world['index'],motor_world['ring'])
        self.assertAlmostEqual(motor_world['middle'],motor_world['little'])
        self.assertAlmostEqual(motor_world['index']-motor_world['middle'],50)

    def test_retained_designs_preserve_signed_phases_and_relative_input(self):
        phases=[]
        for finger in ('index','middle','ring','little'):
            fit=MechanismOptimizer(finger,3)
            document=yaml.safe_load((ROOT/'designs/mechanism_2/candidates/V8'/finger/'mechanism.yaml').read_text())
            mount=next(a for a in document['exoskeleton_attachments'] if a['id']=='dorsal_input_mount')
            phase=mount['input_phase_deg'];phases.append(phase)
            self.assertEqual(phase,fit.problem.input_phase_deg)
            poses=sweep_workspace(document,q_values_deg=[0.,.5,1.]).poses
            np.testing.assert_allclose([p.q_deg for p in poses],[0.,.5,1.])
            for node in document['nodes']:
                np.testing.assert_allclose(poses[0].positions[node['id']],node['initial_position_mm'],atol=1e-7)
        self.assertTrue(any(p<0 for p in phases))
        self.assertTrue(any(p>0 for p in phases))

if __name__=='__main__':unittest.main()
