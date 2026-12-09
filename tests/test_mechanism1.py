"""Mecha1's human-like curl, preserved original reference and common manipulator."""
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
from design_adapters import adapter_from_config
from human_finger_optimizer import HumanFingerOptimizer,bone_clearance,joint_flexion
from mechanism1 import initial_positions,propagate,NAMES
from mechanism_viewer import MechanismViewer
from workspace_sweep import sweep_workspace

class Mechanism1Tests(unittest.TestCase):
    def original(self):return yaml.safe_load((ROOT/'designs/mechanism_1/mechanism.yaml').read_text())
    def candidate(self,name='index'):return yaml.safe_load((ROOT/'designs/mechanism_1/candidates/V2'/name/'mechanism.yaml').read_text())
    def config(self):return yaml.safe_load((ROOT/'src/co-optimization/config/mechanism1/optimization.yaml').read_text())

    def test_original_and_finger_motion_match_independent_distance_solver(self):
        for document,low,high in ((self.original(),-70.,15.),(self.candidate(),0.,38.87)):
            sweep=sweep_workspace(document,q_min=low,q_max=high,steps=171)
            self.assertEqual(len(sweep.poses),171)
            points,margin=propagate(initial_positions(document),[p.q_deg for p in sweep.poses])
            numerical=np.array([[p.positions[n] for n in NAMES] for p in sweep.poses])
            np.testing.assert_allclose(points,numerical,atol=1e-7)
            self.assertTrue(np.all(margin>0))

    def test_all_four_fingers_start_horizontal_and_curl_down_monotonically(self):
        for name in self.config()['curl_limits']:
            doc=self.candidate(name);q=doc['optimization_provenance']['prescribed_input_schedule_deg']
            points,margin=propagate(initial_positions(doc),q);angles=joint_flexion(points)
            np.testing.assert_allclose(angles[0],0.,atol=1e-8)
            self.assertGreater(float(angles[-1].min()),10.)
            self.assertGreaterEqual(float(np.diff(angles,axis=0).min()),-1e-5)
            self.assertLess(float(points[-1,7,1]),-20.)
            self.assertLess(float(abs(angles-np.linspace(0,1,len(q))[:,None]*doc['finger_motion']['target_end_flexion_deg']).max()),5.)
            np.testing.assert_allclose(points[:,:2],np.broadcast_to(points[0,:2],points[:,:2].shape),atol=1e-12)

    def test_synthesis_adjusts_ground_but_keeps_anatomical_spans_fixed(self):
        adapter=adapter_from_config(ROOT,self.config())
        self.assertFalse(adapter.supports_axial_force)
        with self.assertRaises(ValueError):adapter.contact_geometry(None,None,None)
        fit=HumanFingerOptimizer('index',self.config())
        for x in (fit.seed,fit.seed+np.array([1.,2.,3.,1.,-2.,1.,2.,-1.])):
            p=fit.initial(x)
            self.assertEqual(fit.config['objective']['primary'],'human_joint_flexion_tracking')
            self.assertNotIn('HR4_mm',fit.config['fixed_parameters'])
            for i,(a,b) in enumerate((('a','d'),('d','g'),('g','h'))):self.assertAlmostEqual(np.linalg.norm(p[b]-p[a]),fit.lengths[i])
            np.testing.assert_allclose(p['b'],x[:2])
            poses,_,_=fit.motion(x)
            np.testing.assert_allclose(poses[:,1],np.broadcast_to(x[:2],poses[:,1].shape))
        straight=np.array([[p[n] for n in NAMES]])
        self.assertAlmostEqual(bone_clearance(straight)[0],fit.lengths[1])

    def test_clear_triangles_and_adjusted_ground_pass_dense_validation(self):
        for name in self.config()['curl_limits']:
            fit=HumanFingerOptimizer(name,self.config());doc=self.candidate(name)
            p=initial_positions(doc)
            x=np.r_[p['b'],p['c']-p['d'],p['e'],p['f']-p['g']]
            self.assertTrue(fit.validate(x)[0]['accepted'])
            self.assertFalse(np.allclose(p['b'],initial_positions(self.original())['b']))
            height,angle=fit.triangle_shape(x)
            self.assertGreaterEqual(height.min(),6.-1e-5)
            self.assertGreaterEqual(angle.min(),15.-1e-5)
            self.assertEqual(len(doc['display']['ground_vertices_mm']),4)
            self.assertTrue(next(d for d in doc['dimensions'] if d['id']=='L_ab')['optimizable'])
        above=fit.initial(fit.initial_guess(side=1))
        below=fit.initial(fit.initial_guess(side=-1))
        self.assertGreater(above['e'][1],0)
        self.assertLess(below['e'][1],0)

    def test_drag_slider_keys_and_playback_use_the_closed_human_curl(self):
        viewer=MechanismViewer(self.candidate())
        try:
            viewer.slider.set_val(viewer.q[-1]/2)
            self.assertGreater(viewer.index,0)
            viewer.reset();viewer.figure.canvas.draw()
            target=len(viewer.q)*3//4
            start=viewer.axis.transData.transform(viewer.points[0,7])
            end=viewer.axis.transData.transform(viewer.points[target,7]);canvas=viewer.figure.canvas
            canvas.callbacks.process('button_press_event',MouseEvent('button_press_event',canvas,*start,button=1))
            canvas.callbacks.process('motion_notify_event',MouseEvent('motion_notify_event',canvas,*end,button=1))
            canvas.callbacks.process('button_release_event',MouseEvent('button_release_event',canvas,*end,button=1))
            self.assertAlmostEqual(viewer.q[viewer.index],viewer.q[target],delta=.5)
            canvas.callbacks.process('key_press_event',KeyEvent('key_press_event',canvas,key='r'))
            self.assertEqual(viewer.index,viewer.zero)
            viewer.toggle();viewer._tick();viewer.pause();self.assertNotEqual(viewer.index,viewer.zero)
            self.assertEqual(viewer.metadata['fixed_name'],'AB')
        finally:plt.close(viewer.figure)

    def test_mecha2_viewer_fixes_ADE_and_allows_driving_B(self):
        doc=yaml.safe_load((ROOT/'designs/mechanism_2/candidates/V8/index/mechanism.yaml').read_text())
        viewer=MechanismViewer(doc)
        try:
            self.assertEqual(set(viewer.fixed_nodes),{0,3,4})
            viewer.drag_to('b',viewer.points[-1,1]);self.assertEqual(viewer.index,len(viewer.q)-1)
            previous=viewer.index;viewer.drag_to('d',[200.,200.]);self.assertEqual(viewer.index,previous)
            self.assertIsNone(viewer.metadata['angles'])
        finally:plt.close(viewer.figure)

if __name__=='__main__':unittest.main()
