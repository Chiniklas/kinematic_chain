"""Overall analysis retains every finger and creates the motion GIF by default."""
from pathlib import Path
import csv
import shutil
import sys
import tempfile
import unittest
import yaml
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'src/analysis')]
from version_analysis import run_version_analysis

class VersionAnalysisTests(unittest.TestCase):
    def test_analysis_is_combined_with_coordinates_and_a_default_gif(self):
        source=ROOT/'designs/mechanism_2/candidates/V8'
        with tempfile.TemporaryDirectory() as directory:
            version=Path(directory);entries={}
            for name in ('index','little'):
                folder=version/name;folder.mkdir()
                document=yaml.safe_load((source/name/'mechanism.yaml').read_text())
                provenance=document['optimization_provenance']
                for key in ('prescribed_input_schedule_deg','passive_hand_progress_schedule','anatomical_curl_schedule'):
                    provenance[key]=provenance[key][::250]
                provenance['collision_evaluation_poses']=5
                (folder/'mechanism.yaml').write_text(yaml.safe_dump(document))
                old=folder/'analysis';old.mkdir();(old/'obsolete.png').write_text('old view')
                entries[name]={'definition':f'{name}/mechanism.yaml','accepted':True,'analysis':'analysis'}
            (version/'manifest.yaml').write_text(yaml.safe_dump({'version':'test','design':'mechanism2','analysis':'analysis','candidates':entries}))
            output=run_version_analysis(version,gif_frames=3)
            self.assertEqual(output,version/'analysis')
            for name in entries:self.assertFalse((version/name/'analysis').exists())
            with (output/'workspace.csv').open() as stream:rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),10)
            self.assertEqual({r['finger'] for r in rows},{'index','little'})
            self.assertTrue({'A_x_mm','G_y_mm','H_x_mm','R4_x_mm','MCP_x_mm','Tip_y_mm','mechanism_loop_residual_mm'}<=set(rows[0]))
            with Image.open(output/'motion.gif') as animation:self.assertGreater(animation.n_frames,1)
            self.assertTrue((output/'overview.png').is_file())
            self.assertTrue((output/'assemblies.png').is_file())
            with (output/'link_lengths.csv').open() as stream:lengths=list(csv.DictReader(stream))
            self.assertEqual({r['finger'] for r in lengths},{'index','little'})

if __name__=='__main__':unittest.main()
