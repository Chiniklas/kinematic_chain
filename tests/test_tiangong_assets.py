"""Direct MJCF extraction must preserve the supplied hand and upper-body model."""
from pathlib import Path
import hashlib,json,sys,unittest,xml.etree.ElementTree as ET
import mujoco
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/analysis'))
from tiangong_models import load_model,check_controls
from robot_hand_viewer import expand_couplings,coupling_rows


def digest(element):
    canonical=ET.canonicalize(ET.tostring(element,encoding='unicode'),strip_text=True)
    return hashlib.sha256(canonical.encode()).hexdigest()


class TiangongAssetTests(unittest.TestCase):
    def test_existing_xml_structure_is_preserved(self):
        metadata=json.loads((ROOT/'assets/tiangong2pro/source.json').read_text())
        upper=ET.parse(ROOT/'assets/tiangong_upperbody/upperbody.xml').getroot()
        upper.find('compiler').set('meshdir','../meshes')
        self.assertEqual(digest(upper),metadata['source_semantic_sha256'])
        hand=ET.parse(ROOT/'assets/inspire_hand/right_hand.xml').getroot()
        for name,expected in metadata['hand_subtree_sha256'].items():
            body=hand.find(f".//body[@name='{name}']")
            self.assertEqual(digest(body),expected)
        self.assertEqual(digest(hand.find('equality')),metadata['hand_equality_sha256'])
        self.assertEqual(digest(hand.find('actuator')),metadata['hand_actuator_sha256'])

    def test_hand_has_six_independent_controls_and_matches_upper_body_fk(self):
        hand,hd=load_model('hand');upper,ud=load_model('upperbody')
        self.assertEqual((hand.nv,hand.nu,hand.neq),(12,6,6))
        for fraction in (0.,.35,.8):
            for i in range(hand.nu):
                name=hand.actuator(i).name;lo,hi=hand.actuator_ctrlrange[i]
                value=lo+fraction*(hi-lo)
                for model,data in [(hand,hd),(upper,ud)]:
                    joint=model.actuator(name).trnid[0]
                    data.qpos[model.jnt_qposadr[joint]]=value
            for model,data in [(hand,hd),(upper,ud)]:
                expand_couplings(model,data);mujoco.mj_forward(model,data)
            hbase=hd.body('inspire_hand');ubase=ud.body('wrist_roll_r_link')
            hr=hbase.xmat.reshape(3,3);ur=ubase.xmat.reshape(3,3)
            for i in range(hand.njnt):
                name=hand.joint(i).name
                hpoint=hr.T@(hd.xanchor[i]-hbase.xpos)
                upoint=ur.T@(ud.xanchor[upper.joint(name).id]-ubase.xpos)
                np.testing.assert_allclose(hpoint,upoint,atol=1e-10)
            equality_mask=hd.efc_type==mujoco.mjtConstraint.mjCNSTR_EQUALITY
            jacobian=hd.efc_J.reshape(-1,hand.nv)[equality_mask]
            self.assertEqual(hand.nv-np.linalg.matrix_rank(jacobian),6)

    def test_extracted_source_controls_respond_without_retuning(self):
        for kind in ('hand','upperbody'):
            with self.subTest(asset=kind):
                model,_=load_model(kind);report=check_controls(model,kind)
                self.assertEqual(report['status'],'passed')
                self.assertEqual(len(report['responses']),model.nu*2)


if __name__=='__main__':unittest.main()
