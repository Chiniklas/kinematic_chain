"""Direct H closure and anatomical limits for the passive side-mounted hand."""
from pathlib import Path
import copy
import sys
import unittest
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/analysis'),str(ROOT/'src/co-optimization')]
from finger_interface import document_interface
from mechanism1 import initial_positions,propagate,NAMES
from mechanism_viewer import MechanismViewer
from workspace_sweep import sweep_workspace
from side_mount import solve_passive_hand
from side_mount_optimizer import SideMountOptimizer,validate_side_configuration


class SideMountTests(unittest.TestCase):
    def doc(self,finger):
        return yaml.safe_load((ROOT/'designs/mechanism_1/candidates/V5'/finger/'mechanism.yaml').read_text())

    def config(self):
        return yaml.safe_load((ROOT/'src/co-optimization/config/mechanism1/optimization.yaml').read_text())

    def test_passive_hand_cannot_reach_a_target_requiring_hyperextension(self):
        lengths=np.array([40.,25.,20.])
        targets=np.array([[74.,5.],[74.,10.]])
        # A reference requesting upward bending must not bypass the bounds.
        angles,_,error=solve_passive_hand(lengths,[50.,60.,30.],targets,np.full((2,3),-30.),False,False)
        self.assertGreaterEqual(angles.min(),0.)
        self.assertGreater(error.min(),5.)

    def test_all_fingers_close_pin_without_hyperextension_or_reopening(self):
        for finger in ('index','middle','ring','little'):
            doc=self.doc(finger);q=np.array(doc['optimization_provenance']['prescribed_input_schedule_deg'])
            points,margin=propagate(initial_positions(doc),q)
            detail=document_interface(doc,q,points)
            hand=np.array(detail['hand']);angles=np.array(detail['hand_angles'])
            maxima=np.array(doc['finger_motion']['target_end_flexion_deg'])
            np.testing.assert_allclose((hand[:,2]+hand[:,3])/2,points[:,7],atol=1e-5)
            self.assertGreaterEqual(angles.min(),-1e-8)
            self.assertLessEqual((angles-maxima).max(),1e-8)
            self.assertGreaterEqual(np.diff(angles,axis=0).min(),-1e-8)
            self.assertLess(np.diff(angles,axis=0).max(),2.)
            np.testing.assert_allclose(angles[0],0.,atol=1e-8)
            np.testing.assert_allclose(angles[-1],maxima,atol=1e-8)
            lengths=np.array([doc['finger_motion']['phalanx_lengths_mm'][n] for n in ('proximal','middle','distal')])
            np.testing.assert_allclose(np.linalg.norm(np.diff(hand,axis=1),axis=2),np.broadcast_to(lengths,(len(q),3)),atol=1e-9)
            self.assertGreater(margin.min(),1e-6)
            self.assertNotIn('distal_interface',doc)
            self.assertFalse(doc['side_mount_attachment']['HI_present'])
            self.assertFalse(doc['side_mount_attachment']['fixed_DIP_PIP_ratio'])
            self.assertEqual(doc['side_mount_attachment']['passive_hand_freedom_remaining'],1)

    def test_display_replays_exact_pin_on_different_and_cropped_grids(self):
        for finger in ('index','middle','ring','little'):
            doc=self.doc(finger);last=doc['optimization_provenance']['terminal_input_deg']
            for q in (np.linspace(0,last,147),np.linspace(last*.23,last*.81,61)):
                points,_=propagate(initial_positions(doc),q)
                detail=document_interface(doc,q,points)
                self.assertLess(max(detail['closure_error_mm']),1e-5)
                self.assertIsNone(detail['clearance_mm'])

    def test_saved_design_revalidates_bounds_and_shared_mount(self):
        validate_side_configuration(self.config())
        for finger in ('index','middle','ring','little'):
            folder=ROOT/'designs/mechanism_1/candidates/V5'/finger
            config=yaml.safe_load((folder/'input/optimization.yaml').read_text())
            record=yaml.safe_load((folder/'input/configuration.yaml').read_text())
            fit=SideMountOptimizer(finger,config);x=np.array(record['optimized_parameters'])
            self.assertTrue(fit.validate_side(x)[0]['accepted'])
            self.assertTrue(np.all(x[:9]>=fit.lower-1e-7))
            self.assertTrue(np.all(x[:9]<=fit.upper+1e-7))
            p=initial_positions(self.doc(finger))
            np.testing.assert_allclose(p['a'],[0.,10.],atol=1e-8)
            np.testing.assert_allclose(p['b'],[0.,30.],atol=1e-8)

    def test_independent_core_solver_and_interactive_controls(self):
        doc=self.doc('index');last=doc['optimization_provenance']['terminal_input_deg']
        result=sweep_workspace(doc,q_min=0,q_max=last,steps=91)
        numerical=np.array([[pose.positions[n] for n in NAMES] for pose in result.poses])
        exact,_=propagate(initial_positions(doc),[p.q_deg for p in result.poses])
        np.testing.assert_allclose(exact,numerical,atol=1e-7)
        viewer=MechanismViewer(doc)
        try:
            self.assertTrue(viewer.direct_pin);self.assertIsNone(viewer.drive)
            self.assertNotIn('i',viewer.drag_names)
            self.assertEqual(viewer.metadata['fixed_name'],'AB')
            viewer.drag_to('h',viewer.points[-1,7]);self.assertEqual(viewer.index,len(viewer.q)-1)
            viewer.reset();viewer.slider.set_val(viewer.control_angles[-1])
            self.assertEqual(viewer.index,len(viewer.q)-1)
        finally:plt.close(viewer.figure)


if __name__=='__main__':unittest.main()
