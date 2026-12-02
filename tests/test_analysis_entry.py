"""Recursive analysis must not write into frozen inputs or provenance archives."""
from pathlib import Path
import sys,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'src/analysis')]
from run import discover_definitions
class AnalysisEntryTests(unittest.TestCase):
 def test_recursive_discovery_excludes_archives_and_frozen_inputs(self):
  with tempfile.TemporaryDirectory() as directory:
   root=Path(directory)
   paths=[root/'candidate/mechanism.yaml',root/'candidate/input/mechanism.yaml',root/'_archive/old/mechanism.yaml']
   for path in paths:path.parent.mkdir(parents=True,exist_ok=True);path.write_text('{}')
   self.assertEqual(discover_definitions([root]),[paths[0].resolve()])
   self.assertEqual(discover_definitions([paths[1]]),[paths[1].resolve()])
 def test_missing_input_is_an_error(self):
  with tempfile.TemporaryDirectory() as directory:
   with self.assertRaises(FileNotFoundError):discover_definitions([Path(directory)/'missing'])
if __name__=='__main__':unittest.main()
