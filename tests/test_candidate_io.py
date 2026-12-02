"""Candidate export preserves source geometry and separates input and output."""
from pathlib import Path
import copy,csv,sys,tempfile,unittest
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from candidate_io import write_outputs,link_lengths

class CandidateIOTests(unittest.TestCase):
 def test_parameters_are_derived_without_rewriting_source_or_acceptance(self):
  source=yaml.safe_load((ROOT/'designs/mechanism_2/per_finger/index/mechanism.yaml').read_text())
  before=copy.deepcopy(source);result={'status':'rejected_for_test','constraint_acceptance':{'collision_free':False}}
  initial=copy.deepcopy(source);initial['dimensions'][0]['value']+=2
  with tempfile.TemporaryDirectory() as directory:
   folder=Path(directory);write_outputs(folder,source,result,{'availability':'frozen_input_snapshot'},initial)
   self.assertEqual(source,before)
   self.assertEqual(yaml.safe_load((folder/'input/mechanism.yaml').read_text()),initial)
   self.assertEqual(yaml.safe_load((folder/'output/result.yaml').read_text()),result)
   with (folder/'output/link_lengths.csv').open() as stream:rows=list(csv.DictReader(stream))
   self.assertEqual({r['dimension']:float(r['length_mm']) for r in rows},link_lengths(source))
   self.assertNotEqual(yaml.safe_load((folder/'input/mechanism.yaml').read_text())['dimensions'],source['dimensions'])
 def test_native_model_has_no_fabricated_rod(self):
  native={'definition_format':'archived_native_parameters','parameters':{'lengths_mm':{'L_ab':10.,'L_gh':20.}}}
  with tempfile.TemporaryDirectory() as directory:
   folder=Path(directory);write_outputs(folder,native,{'status':'preview_only'},{'availability':'historical_partial'})
   self.assertFalse((folder/'input/mechanism.yaml').exists())
   self.assertNotIn('L_tip_rod',yaml.safe_load((folder/'output/parameters.yaml').read_text())['link_lengths_mm'])
if __name__=='__main__':unittest.main()
