"""Cross-check a saved nonlinear hand motion with independent analysis and rendering."""
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'src/co-optimization'), str(ROOT/'src/analysis')]
from inspire_tip import robot_tip
from mechanism_schema import validate_abstraction, AbstractionError
from combined_analysis import analyze_combined, _finger_joint_points


class InspireTipTests(unittest.TestCase):
    def test_schedule_validation_and_dense_acceptance(self):
        for name in ('index','middle','ring','little'):
            folder = ROOT/'designs/mechanism_2/candidates/V9'/name
            result = yaml.safe_load((folder/'output/result.yaml').read_text())
            report = result['validation']
            self.assertTrue(report['accepted'] and report['monotonic_input'])
            self.assertEqual(report['samples'],10001)
            self.assertLess(report['max_tip_error_mm'],.02)
            self.assertLessEqual(report['maximum_normal_deviation_deg'],3.)
        doc = yaml.safe_load((folder/'mechanism.yaml').read_text())
        schedule = doc['finger_analysis_targets'][0]['joint_flexion_schedule_deg']
        self.assertLess(min(schedule['mcp']),0.)
        schedule['mcp'][1] = -180.
        with self.assertRaises(AbstractionError):
            validate_abstraction(doc)
        schedule['mcp'].pop()
        with self.assertRaises(AbstractionError):
            validate_abstraction(doc)

    def test_replay_matches_recorded_hand_and_registered_robot(self):
        for name in ('index','middle','ring','little'):
            with self.subTest(finger=name):
                folder = ROOT/'designs/mechanism_2/candidates/V9'/name
                doc = yaml.safe_load((folder/'mechanism.yaml').read_text())
                motion = doc['optimization_provenance']
                for key in ('passive_hand_progress_schedule','prescribed_input_schedule_deg'):
                    motion[key] = motion[key][::250]
                result = analyze_combined(doc,fingers=(name,))
                finger = result.fingers[0]
                data = np.loadtxt(folder/'output/trajectory.csv',delimiter=',',skiprows=1)[::250]
                self.assertEqual(len(finger.samples),len(data))
                for sample,row in zip(finger.samples,data):
                    self.assertLess(sample.rod_error_mm,1.e-5)
                    np.testing.assert_allclose(sample.distal_end,row[5:7],atol=1.e-7)
                    rendered = _finger_joint_points(result,finger,sample.progress)[-1]
                    np.testing.assert_allclose(rendered,sample.distal_end,atol=1.e-7)
                robot = robot_tip(name,sum(finger.phalanx_lengths_mm),
                                  data[:,0]*motion['robot_input_fraction_at_closure'])
                robot[:,1] -= result.dorsal_clearance_mm
                np.testing.assert_allclose(robot,data[:,1:3],atol=1.e-7)
