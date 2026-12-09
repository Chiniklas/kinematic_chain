"""Physical transmission closure, inverse motor input and interactive drive joints."""
from pathlib import Path
import sys,copy,unittest
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/analysis'))
from mechanism1 import initial_positions,propagate
from rear_drive import rear_drive_for,invert_motor,load_settings
from mechanism_viewer import MechanismViewer


class RearDriveTests(unittest.TestCase):
    def candidate(self,name='index'):
        return yaml.safe_load((ROOT/'designs/mechanism_1/candidates/V3'/name/'mechanism.yaml').read_text())

    def test_all_four_motor_commands_recover_core_motion_independently(self):
        for name in ('index','middle','ring','little'):
            doc=self.candidate(name);q=np.array(doc['optimization_provenance']['prescribed_input_schedule_deg'])
            points,_=propagate(initial_positions(doc),q)
            drive=rear_drive_for(doc,q,points);motor=np.array(drive['motor_deg']);extra=np.array(drive['poses'])
            self.assertTrue(np.all(np.diff(motor)>0))
            recovered,p=invert_motor(doc,drive,motor)
            np.testing.assert_allclose(recovered,q,atol=1e-8)
            np.testing.assert_allclose(p,extra[:,2],atol=1e-8)
            m,n,p=extra.transpose(1,0,2)
            np.testing.assert_allclose(m,np.broadcast_to(m[0],m.shape),atol=1e-12)
            self.assertAlmostEqual(m[0,0],-35. if name in ('index','ring') else -85.)
            for segment in (n-m,p-n,p-points[:,0],p-points[:,3],p-points[:,4]):
                lengths=np.linalg.norm(segment,axis=1)
                np.testing.assert_allclose(lengths,lengths[0],atol=1e-8)
            self.assertLess(drive['report']['maximum_rigid_length_error_mm'],1e-8)

    def test_reversing_or_impossible_drive_is_rejected(self):
        doc=self.candidate();q=np.linspace(0,38.87,1001);points,_=propagate(initial_positions(doc),q)
        config=load_settings();config['crank_assembly_branch']=1
        with self.assertRaisesRegex(ValueError,'reverses|toggle'):rear_drive_for(doc,q,points,config)
        config=load_settings();config['groups']['near']['pushrod_length_mm']=1000.
        with self.assertRaisesRegex(ValueError,'cannot close'):rear_drive_for(doc,q,points,config)

    def test_motor_slider_and_drive_node_drag_use_closed_poses(self):
        viewer=MechanismViewer(self.candidate())
        try:
            viewer.slider.set_val(viewer.control_angles[-1])
            self.assertEqual(viewer.index,len(viewer.q)-1)
            self.assertGreater(viewer.control_angles[-1],viewer.q[-1])
            viewer.reset();target=len(viewer.q)//2
            viewer.drag_to('n',viewer.drag_points[target,9])
            self.assertEqual(viewer.index,target)
            viewer.drag_to('m',viewer.drag_points[0,8]);self.assertEqual(viewer.index,target)
            viewer.drag_to('p',viewer.drag_points[-1,10]);self.assertEqual(viewer.index,len(viewer.q)-1)
        finally:plt.close(viewer.figure)


if __name__=='__main__':unittest.main()
