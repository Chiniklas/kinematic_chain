"""Palm interference, forward mounting, anatomical source relocation and V6 replay."""
from pathlib import Path
import sys
import unittest
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/analysis'),str(ROOT/'src/co-optimization')]
from side_mount import palm_clearances
from side_mount_optimizer import SideMountOptimizer
from human_measurement import load_measurements
from mechanism1 import initial_positions,propagate,NAMES,DIMENSION_PAIRS
from finger_interface import document_interface
import collision_geometry as scalar
from side_mount import palm_box_vertices

class PalmSideMountTests(unittest.TestCase):
    def test_measurements_are_canonical_and_match_drawings(self):
        records,hand=load_measurements(ROOT)
        self.assertEqual(len(records),5)

    def test_solid_plate_containment_and_ground_AB_are_checked(self):
        settings={'link_radius_mm':2.,'plate_edge_radius_mm':2.}
        p=np.full((1,8,2),100.)
        p[0,0]=[30.,30.];p[0,3]=[30.,-30.];p[0,4]=[-30.,0.]
        clearance=palm_clearances(p,{'length_mm':90.,'width_mm':25.},settings)
        self.assertLess(clearance.min(),-12.5)
        # Put AB through the palm while keeping the other points remote.
        p[:]=100.;p[0,0]=[-45.,-30.];p[0,1]=[-45.,30.]
        self.assertLess(palm_clearances(p,{'length_mm':90.,'width_mm':25.},settings).min(),0.)

    def test_correct_palm_is_below_surface_and_does_not_protrude_past_front(self):
        palm={'length_mm':90.,'width_mm':25.,'front_x_mm':-6.,'top_y_mm':0.}
        np.testing.assert_allclose(palm_box_vertices(palm),[[-96,-25],[-6,-25],[-6,0],[-96,0]])
        settings={'link_radius_mm':2.,'plate_edge_radius_mm':2.,'shape':'hand_model_sagittal_box'}
        p=np.full((1,8,2),100.);p[0,0]=[40,50];p[0,3]=[40,-80];p[0,4]=[-140,-15]
        self.assertLess(palm_clearances(p,palm,settings).min(),-2.)

    def test_palm_penetration_has_an_escape_direction(self):
        settings={'shape':'hand_model_sagittal_box','link_radius_mm':2.,'plate_edge_radius_mm':2.}
        palm={'length_mm':90.,'width_mm':25.}
        points=np.full((1,8,2),100.)
        points[0,0]=[-3,10];points[0,3]=[-1,-10];points[0,4]=[20,50]
        moved=points.copy();moved[:,:,0]+=.5
        self.assertGreater(palm_clearances(moved,palm,settings).min(),palm_clearances(points,palm,settings).min())

    def test_v6_clears_palm_independently_and_keeps_H_10mm_from_tip(self):
        for name in ('index','middle','ring','little'):
            folder=ROOT/'designs/mechanism_1/candidates/V6'/name
            doc=yaml.safe_load((folder/'mechanism.yaml').read_text())
            config=yaml.safe_load((folder/'input/optimization.yaml').read_text())
            frozen=yaml.safe_load((folder/'input/configuration.yaml').read_text())
            fit=SideMountOptimizer(name,config);x=np.array(frozen['optimized_parameters'])
            self.assertTrue(fit.validate_side(x)[0]['accepted'])
            self.assertGreaterEqual(x[3],6.-1e-7)
            pos=initial_positions(doc)
            np.testing.assert_allclose(pos['a'],[0.,10.],atol=1e-8)
            np.testing.assert_allclose(pos['b'],[0.,30.],atol=1e-8)
            q=np.linspace(0,doc['optimization_provenance']['terminal_input_deg'],157)
            p,margin=propagate(pos,q);interface=document_interface(doc,q,p)
            self.assertGreaterEqual(margin.min(),1.-1e-5)
            self.assertLess(max(interface['closure_error_mm']),1e-5)
            self.assertGreaterEqual(min(interface['palm_clearance_mm']),.25-1e-7)
            hand=np.array(interface['hand'])
            np.testing.assert_allclose(np.linalg.norm(p[:,7]-hand[:,3],axis=1),10.,atol=1e-5)
            tangent=(hand[:,3]-hand[:,2])/np.linalg.norm(hand[:,3]-hand[:,2],axis=1)[:,None]
            np.testing.assert_allclose(p[:,7],hand[:,3]-10.*tangent,atol=1e-5)
            ends=np.array(interface['capsule_ends'])[:,-1];radius=interface['capsule_radii_mm'][-1]
            np.testing.assert_allclose(np.sum((ends+radius*tangent-hand[:,3])*tangent,axis=1),0.,atol=1e-8)
            settings=doc['side_mount_attachment']['palm_collision'];palm=doc['side_mount_attachment']['palm']
            box=tuple(tuple(v) for v in palm_box_vertices(palm))
            for k,pose in enumerate(p[::13]):
                values=[]
                for first,last in DIMENSION_PAIRS.values():
                    a=tuple(pose[NAMES.index(first)]);b=tuple(pose[NAMES.index(last)])
                    distance=min(scalar._segment_distance(a,b,box[j-1],box[j]) for j in range(4))
                    if scalar._point_in_polygon(a,box) or scalar._point_in_polygon(b,box):distance=-distance
                    values.append(distance-settings['link_radius_mm'])
                for ids in ((0,3,4),(3,2,6),(6,5,7)):
                    poly=tuple(tuple(pose[i]) for i in ids)
                    distance=min(scalar._segment_distance(poly[j-1],poly[j],box[i-1],box[i]) for j in range(3) for i in range(4))
                    if any(scalar._point_in_polygon(v,box) for v in poly) or any(scalar._point_in_polygon(v,poly) for v in box):distance=-distance
                    values.append(distance-settings['plate_edge_radius_mm'])
                self.assertAlmostEqual(min(values),interface['palm_clearance_mm'][k*13],places=8)

if __name__=='__main__':unittest.main()
