"""Design-specific attachment geometry for the shared planar optimization engine."""
from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import copy
import numpy as np
import yaml

@dataclass(frozen=True)
class DesignAdapter:
    name: str
    surface: str
    rod_length_mm: float
    required_normal_tolerance_deg: float | None = None
    joint_at_H: str = 'revolute'
    joint_at_R4: str = 'revolute'

    def contact_geometry(self, hand_points, distal_length, distal_width):
        tangent = (hand_points[:, 3] - hand_points[:, 2]) / distal_length
        dorsal = np.stack([-tangent[:, 1], tangent[:, 0]], axis=-1)
        contact = (hand_points[:, 2] + hand_points[:, 3]) / 2
        if self.surface == 'palmar':
            return (contact - distal_width * dorsal, tangent, -dorsal)
        return (contact, tangent, dorsal)

    @property
    def supports_axial_force(self):
        return self.joint_at_H == 'revolute' and self.joint_at_R4 == 'revolute'

    def source_definition(self, root, config, finger):
        template = yaml.safe_load((root / config['seed_directory'] / finger / 'mechanism.yaml').read_text())
        if self.name == 'mechanism2':
            return template
        definition = yaml.safe_load((root / config['definition']).read_text())
        result = copy.deepcopy(template)
        result.pop('photo_calibration', None)
        for key in ('nodes', 'bodies', 'joints', 'dimensions', 'loops', 'actuators', 'outputs'):
            result[key] = copy.deepcopy(definition[key])
        result['mechanism'] = copy.deepcopy(definition['mechanism'])
        result['mechanism']['id'] = 'mechanism_3_candidate'
        mount = next((a for a in result['exoskeleton_attachments'] if a['id'] == 'dorsal_input_mount'))
        mount.update(definition['hand']['mount'])
        mount['input_phase_deg'] = 0.0
        result.pop('optimization_provenance', None)
        return result

def adapter_from_config(root: Path, config: dict) -> DesignAdapter:
    name = config['design']
    if name not in ('mechanism2', 'mechanism3'):
        raise ValueError(f'No registered design adapter for {name}')
    if name == 'mechanism2':
        length = float(config['fixed_parameters']['HR4_mm'])
        if length != 10.0:
            raise ValueError('Mechanism 2 requires fixed HR4 = 10 mm')
        return DesignAdapter(name, 'dorsal', length)
    definition = yaml.safe_load((root / config['definition']).read_text())
    interface = definition['distal_attachment']
    return DesignAdapter(name, interface['surface'], float(interface['rod_length_mm']), float(interface['alignment']['tolerance_deg']), interface['joint_at_H'], interface['joint_at_R4'])
