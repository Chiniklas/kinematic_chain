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

    @property
    def mount_node(self):
        return 'a' if self.name == 'mechanism1' else 'd'

    @property
    def fixed_dimension(self):
        return 'L_ab' if self.name == 'mechanism1' else 'L_ad'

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
        if self.name == 'mechanism1':
            mount.update(mechanism_node='a', coordinate_frame='hand', ad_tilt_deg=0.0,
                         alignment_member=['a','b'], alignment='fixed_AB',
                         notes=['A is mounted above the MCP by the configured dorsal clearance.',
                                'AB is fixed; ADE rotates about A.'])
            mount.pop('placement_reference', None)
            result['sources'] = copy.deepcopy(definition['sources'])
            result['display'] = copy.deepcopy(definition['display'])
            rod = next(a for a in result['exoskeleton_attachments'] if a['id']=='distal_output_rod')
            rod.pop('previous_assumption_mm', None)
            rod.update(mechanism_interface='revolute', assumed_length_mm=self.rod_length_mm,
                       optimizable=False, value_source='fixed_design_requirement',
                       status='configured_optimization_interface', closure_tolerance_mm=1e-5,
                       notes=['Fixed 10 mm HR4 rod with revolute joints at H and R4.',
                              'This interface is configured for optimization, not part of the original nominal drawing.'])
            result['mechanism']['id'] = 'mechanism_1_candidate'
        else:
            mount.update(definition['hand']['mount'])
        mount['input_phase_deg'] = 0.0
        result.pop('optimization_provenance', None)
        return result

def adapter_from_config(root: Path, config: dict) -> DesignAdapter:
    name = config['design']
    if name not in ('mechanism1', 'mechanism2', 'mechanism3'):
        raise ValueError(f'No registered design adapter for {name}')
    if name in ('mechanism1', 'mechanism2'):
        length = float(config['fixed_parameters']['HR4_mm'])
        if length != 10.0:
            raise ValueError(f'{name} requires fixed HR4 = 10 mm')
        return DesignAdapter(name, 'dorsal', length)
    definition = yaml.safe_load((root / config['definition']).read_text())
    interface = definition['distal_attachment']
    return DesignAdapter(name, interface['surface'], float(interface['rod_length_mm']), float(interface['alignment']['tolerance_deg']), interface['joint_at_H'], interface['joint_at_R4'])
