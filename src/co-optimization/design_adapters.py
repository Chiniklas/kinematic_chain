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
    rod_length_mm: float | None
    required_normal_tolerance_deg: float | None = None
    joint_at_H: str = 'revolute'
    joint_at_R4: str = 'revolute'

    @property
    def mount_node(self):
        return 'a' if self.name == 'mechanism1' else 'd'

    @property
    def fixed_dimension(self):
        return 'L_ab' if self.name == 'mechanism1' else 'L_ad'

    def contact_geometry(self, hand_points, distal_length, distal_width):
        if self.name=='mechanism1' and self.surface in {'joint_chain','direct_distal_pin','direct_distal_midpoint'}:
            raise ValueError('Mecha1 direct-pin and joint-chain profiles have no external HR4 rod contact model')
        tangent = (hand_points[:, 3] - hand_points[:, 2]) / distal_length
        dorsal = np.stack([-tangent[:, 1], tangent[:, 0]], axis=-1)
        contact = (hand_points[:, 2] + hand_points[:, 3]) / 2
        if self.surface == 'palmar':
            return (contact - distal_width * dorsal, tangent, -dorsal)
        return (contact, tangent, dorsal)

    @property
    def supports_axial_force(self):
        return self.rod_length_mm is not None and self.joint_at_H == 'revolute' and self.joint_at_R4 == 'revolute'

    def source_definition(self, root, config, finger):
        if self.name == 'mechanism1':
            return yaml.safe_load((root/config['definition']).read_text())
        template = yaml.safe_load((root / config['seed_directory'] / finger / config.get('seed_filename', 'mechanism.yaml')).read_text())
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
    if name not in ('mechanism1', 'mechanism2', 'mechanism3'):
        raise ValueError(f'No registered design adapter for {name}')
    if name == 'mechanism1':
        objective=config.get('objective',{}).get('primary')
        if objective=='minimize_side_mount_size':return DesignAdapter(name,'direct_distal_pin',None)
        if objective=='human_joint_flexion_tracking':return DesignAdapter(name,'joint_chain',None)
        if objective=='minimize_maximum_HI_tangent_component' and config['fixed_parameters'].get('HI_mm')==10.:return DesignAdapter(name,'dorsal',10.)
        raise ValueError('Unsupported Mecha1 objective or fixed HI setting')
    if name == 'mechanism2':
        length = float(config['fixed_parameters']['HR4_mm'])
        if length != 10.0:
            raise ValueError(f'{name} requires fixed HR4 = 10 mm')
        return DesignAdapter(name, 'dorsal', length)
    definition = yaml.safe_load((root / config['definition']).read_text())
    interface = definition['distal_attachment']
    return DesignAdapter(name, interface['surface'], float(interface['rod_length_mm']), float(interface['alignment']['tolerance_deg']), interface['joint_at_H'], interface['joint_at_R4'])
