"""Regression checks for the shared optimizer's design and initialization contract."""
from pathlib import Path
import copy
import importlib.util
import sys
import unittest
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
MODULE_DIR=ROOT/'src/co-optimization'
sys.path.insert(0,str(MODULE_DIR))
spec=importlib.util.spec_from_file_location('shared_optimizer',MODULE_DIR/'optimizer.py')
optimizer=importlib.util.module_from_spec(spec);spec.loader.exec_module(optimizer)

class SharedOptimizerTests(unittest.TestCase):
    def config(self,design='mechanism2'):
        return yaml.safe_load((MODULE_DIR/'config'/design/'optimization.yaml').read_text())

    def test_grouped_configs_select_distinct_design_interfaces(self):
        first=self.config();second=self.config('mechanism3')
        optimizer.validate_configuration(first);optimizer.validate_configuration(second)
        dorsal=optimizer.adapter_from_config(ROOT,first)
        palmar=optimizer.adapter_from_config(ROOT,second)
        self.assertEqual((dorsal.surface,dorsal.rod_length_mm),('dorsal',10.))
        self.assertEqual(palmar.surface,'palmar')
        self.assertTrue(dorsal.supports_axial_force)
        self.assertFalse(palmar.supports_axial_force)
        self.assertEqual(palmar.required_normal_tolerance_deg,1e-6)

    def test_every_finger_starts_straight_with_fixed_normal_rod(self):
        config=self.config()
        for name,cap in config['curl_limits'].items():
            with self.subTest(finger=name):
                fit=optimizer.MechanismOptimizer(name,3,config)
                points,lengths,valid=fit.geometry(np.r_[fit.x0,1.,2.])
                delta=points[0,7]-fit.r4[0]
                self.assertAlmostEqual(np.linalg.norm(delta),10.,places=10)
                self.assertAlmostEqual(float(delta@fit.tangent[0]),0.,places=10)
                self.assertGreater(float(delta@fit.normal[0]),0.)
                np.testing.assert_allclose(fit.hand[0,:,1],-fit.mount,atol=1e-12)
                self.assertNotIn('L_tip_rod',fit.bounds_len)
                maxima=np.array(list(yaml.safe_load((ROOT/'designs/measurements/hand.yaml').read_text())['fingers'][name]['joint_flexion_max_deg'].values()))
                np.testing.assert_allclose(np.rad2deg(fit.angles),maxima*cap)

    def test_mechanism3_contact_matches_its_original_anatomy_definition(self):
        sys.path.insert(0,str(ROOT/'src/analysis'))
        from mechanism3_analysis import load_definition,hand_geometry
        definition=load_definition(ROOT/'designs/mechanism_3/mechanism.yaml')
        fit=optimizer.MechanismOptimizer('index',5,self.config('mechanism3'))
        for k,progress in enumerate(fit.s):
            expected=hand_geometry(definition,'index',progress*fit.cap)
            np.testing.assert_allclose(fit.r4[k],expected['contact'],atol=1e-10)
            np.testing.assert_allclose(fit.normal[k],-expected['dorsal_normal'],atol=1e-10)

    def test_shared_collision_geometry_is_complete_for_both_adapters(self):
        for design in ('mechanism2','mechanism3'):
            fit=optimizer.MechanismOptimizer('index',3,self.config(design))
            points,_,_=fit.geometry(np.r_[fit.x0,1.,2.])
            residual=fit.collisions(points)
            self.assertTrue(np.all(np.isfinite(residual)))
            for progress in (0.,.5,1.):
                capsules=fit.module._hand_capsules(fit.problem,fit.objective,progress)
                self.assertEqual(len(capsules),4)
                self.assertTrue(all(np.isfinite(value) for _,a,b,radius in capsules for value in (*a,*b,radius)))

    def test_configuration_rejects_unsupported_or_misleading_settings(self):
        for mutation in ('rod','spread','objective','grid'):
            config=copy.deepcopy(self.config())
            if mutation=='rod':config['fixed_parameters']['HR4_mm']=20.
            if mutation=='spread':config['initial_condition']['spread_deg']=10.
            if mutation=='objective':config['objective']['rod_length_is_variable']=True
            if mutation=='grid':config['solver']['validation_samples']=2
            with self.subTest(mutation=mutation),self.assertRaises(ValueError):
                optimizer.validate_configuration(config)

    def test_rejected_nonmonotonic_motion_produces_explicit_analysis_status(self):
        import tempfile
        from run import run_analysis
        reference=yaml.safe_load((ROOT/'designs/mechanism_2/candidates/V7/index/mechanism.yaml').read_text())
        reference['optimization_provenance']['hand_motion_feasible']=False
        reference['optimization_provenance']['prescribed_input_schedule_deg']=[0.,2.,1.]
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory);definition=folder/'mechanism.yaml'
            definition.write_text(yaml.safe_dump(reference))
            run_analysis(definition,folder/'analysis',('index',))
            for kind in ('abstraction','workspace','torque'):
                status=yaml.safe_load((folder/'analysis'/kind/'status.yaml').read_text())
                self.assertEqual(status['status'],'rejected_motion')
            self.assertFalse((folder/'analysis/workspace/combined_samples.csv').exists())

    def test_palmar_attachment_is_replayed_on_the_lower_surface(self):
        sys.path.insert(0,str(ROOT/'src/analysis'))
        from combined_analysis import _distal_contact_geometry
        fit=optimizer.MechanismOptimizer('index',5,self.config('mechanism3'))
        for k,progress in enumerate(fit.s):
            _,_,contact=_distal_contact_geometry(fit.objective.data,float(progress),10.,fit.mount,'distal_phalanx_lower_palmar')
            np.testing.assert_allclose(contact,fit.r4[k],atol=1e-10)

if __name__=='__main__':unittest.main()
