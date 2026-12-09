"""Palmar R4 placement, HI normal constraint, and unchanged inherited core."""
from pathlib import Path
import copy
import sys
import unittest
import tempfile
import numpy as np
import yaml
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/analysis'))
from mechanism_schema import AbstractionError, load_abstraction
from plot_combined_abstraction import draw_combined_abstraction
from mechanism3_analysis import (analyze, load_definition, crosses_distal_interior,
                                  hand_geometry, interface_metrics, validate_definition, rendering_model)


class Mechanism3Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = load_definition(ROOT/'designs/mechanism_3/mechanism.yaml')

    def test_anatomy_has_one_external_source_and_resolves_relative_paths(self):
        definition = yaml.safe_load((ROOT/'designs/mechanism_3/mechanism.yaml').read_text())
        self.assertEqual(set(definition['hand']), {'definition', 'reference_finger', 'mount'})
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory); (folder/'model').mkdir()
            (folder/'model/mechanism.yaml').write_text(yaml.safe_dump(definition))
            hand = yaml.safe_load((ROOT/'designs/measurements/hand.yaml').read_text())
            hand['fingers']['index']['phalanx_lengths_mm']['distal'] = 29.
            (folder/'hand.yaml').write_text(yaml.safe_dump(hand))
            loaded = load_definition(folder/'model/mechanism.yaml')
            self.assertEqual(loaded['hand']['fingers']['index']['phalanx_lengths_mm']['distal'], 29.)
        bad = copy.deepcopy(definition); bad['hand']['palm'] = {}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'mechanism.yaml'; path.write_text(yaml.safe_dump(bad))
            with self.assertRaises(AbstractionError):load_definition(path)

    def test_inherited_core_and_anatomy_are_unchanged(self):
        parent = load_abstraction(ROOT/'designs/mechanism_2/nominal/mechanism.yaml')
        self.assertEqual({n['id']:n['initial_position_mm'] for n in self.data['nodes']},
                         {n['id']:n['initial_position_mm'] for n in parent['nodes']})
        self.assertEqual({r['id']:r['value'] for r in self.data['dimensions']},
                         {r['id']:r['value'] for r in parent['dimensions']})
        self.assertEqual(self.data['joints'], parent['joints'])
        self.assertEqual(self.data['loops'], parent['loops'])
        for target in parent['finger_analysis_targets']:
            self.assertEqual(self.data['hand']['fingers'][target['objective']['finger']]['phalanx_lengths_mm'], target['phalanx_lengths_mm'])
        self.assertNotIn('i', [n['id'] for n in self.data['nodes']])
        self.assertEqual(self.data['distal_attachment']['alias'], 'I')
        self.assertEqual(self.data['distal_attachment']['id'], 'R4')

    def test_r4_follows_the_rotating_palmar_surface(self):
        for finger in self.data['hand']['fingers']:
            for progress in (0., .37, 1.):
                g = hand_geometry(self.data, finger, progress)
                fraction = self.data['distal_attachment']['longitudinal_fraction']
                dorsal = g['joints'][-2] + fraction*(g['joints'][-1]-g['joints'][-2])
                delta = g['contact'] - dorsal
                self.assertAlmostEqual(float(delta@g['tangent']), 0., places=10)
                self.assertAlmostEqual(float(delta@g['dorsal_normal']), -self.data['hand']['phalanx_widths_mm']['distal'], places=10)

    def test_surface_location_is_derived_from_parameters(self):
        changed = copy.deepcopy(self.data)
        changed['distal_attachment']['longitudinal_fraction'] = .75
        changed['distal_attachment']['surface_offset_mm'] = 2.
        changed['hand']['phalanx_widths_mm']['distal'] = 14.
        before = hand_geometry(self.data, 'index', .4)
        after = hand_geometry(changed, 'index', .4)
        delta = after['contact']-before['contact']
        self.assertAlmostEqual(float(delta@after['tangent']), .25*changed['hand']['fingers']['index']['phalanx_lengths_mm']['distal'])
        self.assertAlmostEqual(float(delta@after['dorsal_normal']), -6.)

    def test_normal_alignment_and_length_are_both_required(self):
        g = hand_geometry(self.data, 'index', .37)
        length = self.data['distal_attachment']['rod_length_mm']
        normal_h = g['contact'] - length*g['dorsal_normal']
        valid = interface_metrics(self.data, g, normal_h)
        self.assertTrue(valid['interface_geometry_satisfied'])
        sideways = interface_metrics(self.data, g, g['contact']+length*g['tangent'])
        self.assertTrue(sideways['rod_closure_satisfied'])
        self.assertFalse(sideways['normal_constraint_satisfied'])
        self.assertAlmostEqual(sideways['normal_deviation_deg'], 90.)
        short = interface_metrics(self.data, g, g['contact']-length*.5*g['dorsal_normal'])
        self.assertTrue(short['normal_constraint_satisfied'])
        self.assertFalse(short['rod_closure_satisfied'])

    def test_distal_crossing_is_not_hidden_by_perpendicularity(self):
        g = hand_geometry(self.data, 'index', 0.)
        length = self.data['distal_attachment']['rod_length_mm']
        self.assertTrue(crosses_distal_interior(self.data, g, g['contact']+length*g['dorsal_normal']))
        self.assertFalse(crosses_distal_interior(self.data, g, g['contact']-length*g['dorsal_normal']))

    def test_invalid_attachment_and_duplicate_actuator_site_are_rejected(self):
        for field, value in [('surface','dorsal'), ('longitudinal_fraction',1.1), ('rod_length_mm',0), ('mechanism_endpoint_relocated',True)]:
            with self.subTest(field=field):
                d = copy.deepcopy(self.data); d['distal_attachment'][field] = value
                with self.assertRaises(AbstractionError):validate_definition(d)
        d = copy.deepcopy(self.data); d['vibration_actuator']['mount_attachment'] = 'another_joint'
        with self.assertRaises(AbstractionError):validate_definition(d)

    def test_shared_renderer_keeps_h_and_omits_explanatory_callouts(self):
        positions = {n['id']: tuple(n['initial_position_mm']) for n in self.data['nodes']}
        from mechanism3_analysis import core_in_hand_frame
        positions = core_in_hand_frame(self.data, positions)
        geometry = hand_geometry(self.data, 'index', 0.)
        figure, axes = draw_combined_abstraction(
            rendering_model(self.data, 'index', geometry), physical_positions=positions,
            annotate_interfaces=False, title='Mechanism 3', footer='Dimensions in mm')
        try:
            h_index = next(i for i, n in enumerate(self.data['nodes']) if n['id'] == 'h')
            np.testing.assert_allclose(axes.collections[h_index].get_offsets()[0], positions['h'])
            labels = [text.get_text() for text in axes.texts]
            self.assertFalse(any('underside' in text or 'I = R4' in text for text in labels))
            self.assertIn('R4', labels)
        finally:
            plt.close(figure)

    def test_incompatible_seed_is_reported_as_unaccepted(self):
        d = copy.deepcopy(self.data); d['analysis']['workspace_sweep']['steps'] = 11
        summary, rows, _ = analyze(d, ('index',))
        self.assertFalse(summary['accepted_design'])
        self.assertFalse(summary['fingers']['index']['all_interface_constraints_satisfied'])
        self.assertFalse(summary['force_equilibrium_solved'])
        self.assertFalse(summary['core_geometry_relocated'])
        self.assertTrue(any(r['straight_HI_crosses_distal_interior'] for r in rows))


if __name__ == '__main__':unittest.main()
