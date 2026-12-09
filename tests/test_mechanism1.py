"""Mecha1 ground/input inversion, independent loop replay and manipulator controls."""
from pathlib import Path
import os
os.environ.setdefault('MPLBACKEND','Agg')
import sys
import unittest
import numpy as np
import yaml
import matplotlib.pyplot as plt
from matplotlib.backend_bases import MouseEvent,KeyEvent

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/co-optimization'),str(ROOT/'src/analysis')]
from optimizer import MechanismOptimizer,mechanism_document,validate_configuration
from mechanism1 import initial_positions,propagate,NAMES
from mechanism1_viewer import Mechanism1Viewer
from workspace_sweep import sweep_workspace
from combined_analysis import analyze_combined
import collision_geometry

class Mechanism1Tests(unittest.TestCase):
    def definition(self):return yaml.safe_load((ROOT/'designs/mechanism_1/mechanism.yaml').read_text())
    def config(self):return yaml.safe_load((ROOT/'src/co-optimization/config/mechanism1/optimization.yaml').read_text())

    def test_native_analytic_motion_matches_independent_distance_solver(self):
        document=self.definition()
        sweep=sweep_workspace(document,q_min=-70.,q_max=15.,steps=171)
        self.assertEqual(len(sweep.poses),171)
        points,margin=propagate(initial_positions(document),[p.q_deg for p in sweep.poses])
        self.assertTrue(np.all(margin>0))
        numerical=np.array([[p.positions[n] for n in NAMES] for p in sweep.poses])
        np.testing.assert_allclose(points,numerical,atol=1e-7)
        np.testing.assert_allclose(points[:,:2],np.broadcast_to(points[0,:2],points[:,:2].shape),atol=1e-12)
        self.assertGreater(np.linalg.norm(points[0,3]-points[-1,3]),10.)

    def test_optimizer_preserves_AB_and_starts_with_fixed_normal_rod_for_each_finger(self):
        config=self.config();validate_configuration(config)
        for finger in config['curl_limits']:
            fit=MechanismOptimizer(finger,3,config)
            p,lens,margin=fit.geometry(np.r_[fit.x0,1.,2.])
            np.testing.assert_allclose(p[:,:2],np.broadcast_to(p[0,:2],p[:,:2].shape),atol=1e-12)
            self.assertGreater(np.linalg.norm(p[-1,3]-p[0,3]),.1)
            delta=p[0,7]-fit.r4[0]
            self.assertAlmostEqual(np.linalg.norm(delta),10.,places=10)
            self.assertAlmostEqual(float(delta@fit.tangent[0]),0.,places=10)
            self.assertEqual(fit.adapter.fixed_dimension,'L_ab')
            self.assertEqual(fit.source['actuators'][0]['driven_node'],'d')
            self.assertEqual(len(fit.collisions(p)),sum(fit.collision_group_sizes))

    def test_moving_ADE_and_D_are_not_treated_as_ground_in_collision_checks(self):
        fit=MechanismOptimizer('index',3,self.config())
        points,_,_=fit.geometry(np.r_[fit.x0,1.,2.])
        p={n:tuple(points[0,j]) for j,n in enumerate(NAMES)}
        segments=dict((name,(a,b)) for name,a,b in collision_geometry._mechanism_segments(fit.problem,p,12.))
        self.assertNotIn('L_ab',segments)
        self.assertIn('L_ad',segments)
        np.testing.assert_allclose(segments['L_ad'][1],p['d'],atol=1e-12)
        self.assertAlmostEqual(np.linalg.norm(np.array(segments['L_ad'][0])-p['a']),12.)
        np.testing.assert_allclose(segments['L_de'],[p['d'],p['e']],atol=1e-12)
        plates=dict(collision_geometry._mechanism_polygons(fit.problem,p,12.))
        self.assertIn('input_body',plates)
        self.assertNotIn('ground',plates)

    def test_exported_replay_stays_in_A_mounted_hand_frame(self):
        fit=MechanismOptimizer('index',3,self.config());x=np.r_[fit.x0,1.,2.]
        points,_,_=fit.geometry(x)
        doc=mechanism_document(fit,x,np.array([0.,1.,2.]),fit.s,{'monotonic_input':True},'test')
        combined=analyze_combined(doc,fingers=('index',))
        np.testing.assert_allclose([s.h for s in combined.fingers[0].samples],points[:,7],atol=1e-7)
        self.assertAlmostEqual(combined.fingers[0].samples[0].rod_error_mm,0.,places=9)
        fixed={n['id'] for n in doc['nodes'] if n['fixed']}
        self.assertEqual(fixed,{'a','b'})
        values={r['id']:r for r in doc['dimensions']}
        self.assertFalse(values['L_ab']['optimizable']);self.assertTrue(values['L_ad']['optimizable'])

    def test_slider_pointer_drag_keys_and_playback_preserve_a_single_closed_motion(self):
        viewer=Mechanism1Viewer(self.definition())
        try:
            viewer.slider.set_val(-45.)
            self.assertAlmostEqual(viewer.q[viewer.index],-45.)
            viewer.reset();viewer.figure.canvas.draw()
            first=viewer.axis.transData.transform(viewer.points[viewer.index,7])
            desired=int(np.argmin(abs(viewer.q+60.)))
            last=viewer.axis.transData.transform(viewer.points[desired,7])
            canvas=viewer.figure.canvas
            canvas.callbacks.process('button_press_event',MouseEvent('button_press_event',canvas,*first,button=1))
            canvas.callbacks.process('motion_notify_event',MouseEvent('motion_notify_event',canvas,*last,button=1))
            canvas.callbacks.process('button_release_event',MouseEvent('button_release_event',canvas,*last,button=1))
            self.assertAlmostEqual(viewer.q[viewer.index],-60.,delta=.5)
            canvas.callbacks.process('key_press_event',KeyEvent('key_press_event',canvas,key='r'))
            self.assertEqual(viewer.index,viewer.zero)
            viewer.toggle();self.assertTrue(viewer.running);viewer._tick()
            self.assertNotEqual(viewer.index,viewer.zero)
            viewer.pause();self.assertFalse(viewer.running)
            self.assertLess(viewer.report['maximum_dimension_error_mm'],1e-8)
        finally:plt.close(viewer.figure)

if __name__=='__main__':unittest.main()
