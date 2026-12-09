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
    def candidate(self,name='index'):return yaml.safe_load((ROOT/'designs/mechanism_1/candidates/V3'/name/'mechanism.yaml').read_text())
    def config(self):return yaml.safe_load((ROOT/'designs/mechanism_1/candidates/V3/index/input/optimization.yaml').read_text())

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

    def test_shared_ground_and_span_offsets_are_separate_from_human_anatomy(self):
        adapter=adapter_from_config(ROOT,self.config())
        self.assertFalse(adapter.supports_axial_force)
        with self.assertRaises(ValueError):adapter.contact_geometry(None,None,None)
        for name in self.config()['curl_limits']:
            fit=HumanFingerOptimizer(name,self.config())
            for x in (fit.seed,fit.seed+np.array([1.,2.,3.,1.,-2.,1.,2.,-1.,3.])):
                p=fit.initial(x)
                np.testing.assert_allclose(p['a'],[0.,10.])
                np.testing.assert_allclose(p['b'],[0.,30.])
                for i,(a,b) in enumerate((('a','d'),('d','g'),('g','h'))):
                    self.assertAlmostEqual(np.linalg.norm(p[b]-p[a]),fit.lengths[i]+x[-3+i])
                poses,_,_=fit.motion(x)
                np.testing.assert_allclose(poses[:,:2],np.broadcast_to([p['a'],p['b']],poses[:,:2].shape))
            self.assertNotIn('HR4_mm',fit.config['fixed_parameters'])

    def test_clear_triangles_shared_mount_and_offsets_pass_dense_validation(self):
        from finger_analysis import human_reference
        for name in self.config()['curl_limits']:
            fit=HumanFingerOptimizer(name,self.config());doc=self.candidate(name)
            p=initial_positions(doc);x=fit.parameters_from_document(doc)
            report=fit.validate(x)[0]
            self.assertTrue(report['accepted'])
            np.testing.assert_allclose(p['a'],[0.,10.]);np.testing.assert_allclose(p['b'],[0.,30.])
            np.testing.assert_allclose(p['b']-p['a'],[0.,20.])
            self.assertLessEqual(abs(x[-3:]).max(),5.+1e-5)
            height,angle=fit.triangle_shape(x)
            self.assertGreaterEqual(height.min(),6.-1e-5);self.assertGreaterEqual(angle.min(),15.-1e-5)
            self.assertEqual(len(doc['display']['ground_vertices_mm']),4)
            self.assertFalse(next(d for d in doc['dimensions'] if d['id']=='L_ab')['optimizable'])
            self.assertTrue(next(d for d in doc['dimensions'] if d['id']=='L_ad')['optimizable'])
            human=human_reference(doc,[0.,1.])
            np.testing.assert_allclose(human[:,0],[ [0.,0.],[0.,0.] ])
            np.testing.assert_allclose(np.linalg.norm(np.diff(human,axis=1),axis=2),np.broadcast_to(fit.lengths,(2,3)))
            self.assertAlmostEqual(bone_clearance(np.array([[p[n] for n in NAMES]]))[0],fit.geometry(x)[2][1])
        self.assertGreater(fit.geometry(fit.initial_guess(side=1))[1][3],0)
        self.assertLess(fit.geometry(fit.initial_guess(side=-1))[1][3],0)

    def test_historical_v2_remains_replayable_with_frozen_inputs(self):
        for name in self.config()['curl_limits']:
            folder=ROOT/'designs/mechanism_1/candidates/V2'/name
            cfg=yaml.safe_load((folder/'input/optimization.yaml').read_text())
            doc=yaml.safe_load((folder/'mechanism.yaml').read_text())
            fit=HumanFingerOptimizer(name,cfg)
            self.assertTrue(fit.validate(fit.parameters_from_document(doc))[0]['accepted'])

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
