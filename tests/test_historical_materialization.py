"""Historical design reconstruction uses the shared solver, without an optimizer."""
from pathlib import Path
import sys
import unittest
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from normalize_candidate_versions import ARCHIVE, read_record, recorded_result, v5_mechanism

class HistoricalMaterializationTests(unittest.TestCase):
    def test_v5_reconstruction_preserves_both_installed_phase_branches(self):
        for finger in ('ring','little'):
            with self.subTest(finger=finger):
                source=ARCHIVE/'ring_little_reoptimization'/finger/'parameters.json'
                reconstructed=v5_mechanism(finger,read_record(source),recorded_result(source))
                retained=yaml.safe_load((ROOT/'designs/mechanism_2/candidates/V5'/finger/'mechanism.yaml').read_text())
                self.assertEqual(reconstructed['dimensions'],retained['dimensions'])
                self.assertEqual(reconstructed['optimization_provenance'],retained['optimization_provenance'])
                for actual,expected in zip(reconstructed['nodes'],retained['nodes']):
                    np.testing.assert_allclose(actual['initial_position_mm'],expected['initial_position_mm'],atol=1e-7)

if __name__=='__main__':unittest.main()
