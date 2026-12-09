"""Fixed dorsal HI, full hand travel and finite-size interference acceptance."""
from pathlib import Path
import sys,unittest,copy
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/analysis'),str(ROOT/'src/co-optimization')]
from finger_interface import attachment_geometry,hand_capsules,hand_clearances,segment_distance,document_interface
from mechanism1 import initial_positions,propagate,NAMES,DIMENSION_PAIRS
from mechanism_viewer import MechanismViewer
from workspace_sweep import sweep_workspace
from finger_interface_optimizer import validate_interface_configuration
from design_adapters import adapter_from_config
import collision_geometry as scalar


class FingerInterfaceTests(unittest.TestCase):
    def config(self):return yaml.safe_load((ROOT/'designs/mechanism_1/candidates/V4/index/input/optimization.yaml').read_text())
    def doc(self,finger):return yaml.safe_load((ROOT/'designs/mechanism_1/candidates/V4'/finger/'mechanism.yaml').read_text())

    def test_collinear_disjoint_segments_do_not_intersect(self):
        value=segment_distance(np.array([0.,0.]),np.array([1.,0.]),np.array([3.,0.]),np.array([4.,0.]))
        self.assertAlmostEqual(float(value),2.)

    def test_HI_configuration_requires_fixed_length_and_positive_clearance(self):
        config=self.config();validate_interface_configuration(config)
        adapter=adapter_from_config(ROOT,config)
        self.assertEqual(adapter.rod_length_mm,10.)
        for field in ('length','clearance','contact'):
            bad=copy.deepcopy(config)
            if field=='length':bad['fixed_parameters']['HI_mm']=12.
            if field=='clearance':bad['acceptance']['minimum_hand_clearance_mm']=0.
            if field=='contact':bad['collision_model']['I_contact_exclusion_mm']=10.
            with self.assertRaises(ValueError):validate_interface_configuration(bad)

    def test_four_fingers_cover_full_hand_travel_with_fixed_HI_and_clearance(self):
        for name in ('index','middle','ring','little'):
            doc=self.doc(name);q=np.array(doc['optimization_provenance']['prescribed_input_schedule_deg'])
            points,margin=propagate(initial_positions(doc),q)
            detail=document_interface(doc,q,points);progress=np.array(detail['progress'])
            self.assertAlmostEqual(progress[0],0.,places=8);self.assertAlmostEqual(progress[-1],1.,places=8)
            self.assertTrue(np.all(np.diff(q)>0));self.assertTrue(np.all(np.diff(progress)>0))
            self.assertLess(max(detail['closure_error_mm']),1e-5)
            self.assertGreaterEqual(min(detail['clearance_mm']),.25-1e-5)
            self.assertGreater(float(margin.min()),0.)
            np.testing.assert_allclose(points[0,7]-np.array(detail['I'][0]),[0.,10.],atol=1e-7)
            np.testing.assert_allclose(np.array(detail['hand'])[0,:,1],0.,atol=1e-9)
            self.assertEqual(doc['distal_interface']['H_joint'],'revolute');self.assertEqual(doc['distal_interface']['I_joint'],'revolute')
            self.assertFalse('maximum_tracking_error_deg' in self.config()['acceptance'])
            # A different display grid must solve HI closure, not interpolate a stretching rod.
            qq=np.linspace(0,q[-1],147);pp,_=propagate(initial_positions(doc),qq)
            self.assertLess(max(document_interface(doc,qq,pp)['closure_error_mm']),1e-5)

    def test_hand_clearance_matches_independent_scalar_geometry(self):
        for name in ('index','middle','ring','little'):
            doc=self.doc(name);q=np.array(doc['optimization_provenance']['prescribed_input_schedule_deg'])[::50]
            points,_=propagate(initial_positions(doc),q);detail=document_interface(doc,q,points)
            settings=doc['distal_interface']['collision_model']
            for k,p in enumerate(points):
                ha=np.array(detail['capsule_starts'][k]);hb=np.array(detail['capsule_ends'][k]);hr=detail['capsule_radii_mm'];values=[]
                for a,b in DIMENSION_PAIRS.values():
                    aa=p[NAMES.index(a)];bb=p[NAMES.index(b)]
                    values.extend(scalar._segment_distance(tuple(aa),tuple(bb),tuple(c),tuple(d))-settings['link_radius_mm']-r for c,d,r in zip(ha,hb,hr))
                for ids in ((0,3,4),(3,2,6),(6,5,7)):
                    poly=tuple(tuple(p[j]) for j in ids)
                    for c,d,r in zip(ha,hb,hr):
                        distance=min(scalar._segment_distance(tuple(c),tuple(d),poly[j-1],poly[j]) for j in range(3))
                        if scalar._point_in_polygon(tuple(c),poly) or scalar._point_in_polygon(tuple(d),poly):distance=-distance
                        values.append(distance-r-settings['plate_edge_radius_mm'])
                i=np.array(detail['I'][k]);h=p[7]
                for j,(c,d,r) in enumerate(zip(ha,hb,hr)):
                    end=i+(h-i)*settings['I_contact_exclusion_mm']/10
                    values.append(scalar._segment_distance(tuple(h),tuple(end),tuple(c),tuple(d))-settings['HI_radius_mm']-r)
                self.assertAlmostEqual(min(values),detail['clearance_mm'][k],places=8)

    def test_input_solver_matches_independent_core_constraints(self):
        doc=self.doc('index');last=doc['optimization_provenance']['terminal_input_deg']
        result=sweep_workspace(doc,q_min=0,q_max=last,steps=91)
        q=np.array([p.q_deg for p in result.poses]);p,_=propagate(initial_positions(doc),q)
        numerical=np.array([[pose.positions[n] for n in NAMES] for pose in result.poses])
        np.testing.assert_allclose(p,numerical,atol=1e-7)

    def test_viewer_uses_passive_hand_and_excludes_rear_motor(self):
        viewer=MechanismViewer(self.doc('index'))
        try:
            self.assertIsNone(viewer.drive);self.assertIsNotNone(viewer.interface)
            viewer.drag_to('i',viewer.drag_points[-1,8]);self.assertEqual(viewer.index,len(viewer.q)-1)
            viewer.reset();viewer.slider.set_val(viewer.control_angles[-1]);self.assertEqual(viewer.index,len(viewer.q)-1)
            self.assertNotEqual(viewer.metadata['angles'][0],[0.,0.,0.])
        finally:plt.close(viewer.figure)


if __name__=='__main__':unittest.main()
