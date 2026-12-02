#!/usr/bin/env python3
"""Analyze Mechanism 3's palmar distal attachment from one YAML definition.

This evaluates the inherited core against the new interface requirements. It does
not relocate H, prescribe a joint at H, or solve force equilibrium.
"""
from __future__ import annotations

import argparse
import csv
import copy
import math
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
import yaml

from mechanism_schema import AbstractionError, load_abstraction, validate_abstraction
from workspace_sweep import sweep_workspace
from plot_combined_abstraction import draw_combined_abstraction

SEGMENTS = ('proximal', 'middle', 'distal')
JOINTS = ('mcp', 'pip', 'dip')


def _positive(value: Any, label: str, allow_zero: bool = False) -> float:
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or (value < 0 if allow_zero else value <= 0)):
        raise AbstractionError(f'{label} must be a finite {"nonnegative" if allow_zero else "positive"} number')
    return float(value)


def load_definition(path: Path) -> dict[str, Any]:
    """Resolve anatomy relative to the definition, independent of the working directory."""
    path = path.resolve()
    data = load_abstraction(path)
    hand = data['hand']
    if set(hand) != {'definition', 'reference_finger', 'mount'}:
        raise AbstractionError('hand dimensions belong only in the referenced hand YAML')
    if not isinstance(hand['definition'], str) or not hand['definition']:
        raise AbstractionError('hand.definition must reference a local hand YAML')
    hand_path = (path.parent / hand['definition']).resolve()
    anatomy = yaml.safe_load(hand_path.read_text())
    if not isinstance(anatomy, dict) or anatomy.get('schema_version') != 1 or anatomy.get('units') != 'mm':
        raise AbstractionError('hand YAML requires schema_version: 1 and units: mm')
    data['hand'] = {**hand, **{key: anatomy[key] for key in ('palm', 'phalanx_widths_mm', 'fingers')}}
    validate_definition(data)
    return data


def validate_definition(data: dict[str, Any]) -> None:
    validate_abstraction(data)
    if data['mechanism']['id'] != 'mechanism_3':
        raise AbstractionError('this analyzer requires mechanism_3')
    hand = data['hand']; attachment = data['distal_attachment']
    if attachment['id'] != 'R4' or attachment['alias'] != 'I':
        raise AbstractionError('I must be the alias of R4, not a second attachment')
    if attachment['phalanx'] != 'distal' or attachment['surface'] != 'palmar':
        raise AbstractionError('Mechanism 3 requires the distal palmar surface')
    fraction = attachment['longitudinal_fraction']
    if isinstance(fraction, bool) or not isinstance(fraction, (int, float)) or not 0 <= fraction <= 1:
        raise AbstractionError('longitudinal_fraction must be within [0, 1]')
    nodes = {n['id'] for n in data['nodes']}
    if attachment['mechanism_node'] not in nodes or hand['mount']['mechanism_node'] not in nodes:
        raise AbstractionError('attachment and mount must name defined core nodes')
    if attachment['mechanism_endpoint_relocated'] is not False:
        raise AbstractionError('the inherited H position must not be relocated')
    alignment = attachment['alignment']
    if alignment['type'] != 'perpendicular_to_phalanx' or alignment['required'] is not True:
        raise AbstractionError('HI normal alignment must be a required constraint')
    _positive(alignment['tolerance_deg'], 'alignment tolerance')
    _positive(attachment['rod_length_mm'], 'HI length')
    _positive(attachment['closure_tolerance_mm'], 'closure tolerance')
    _positive(attachment['surface_offset_mm'], 'surface offset', True)
    _positive(attachment['allowed_contact_radius_mm'], 'contact radius', True)
    _positive(hand['mount']['dorsal_clearance_mm'], 'mount clearance', True)
    tilt = hand['mount']['ad_tilt_deg']
    if not isinstance(tilt, (int, float)) or not math.isfinite(tilt):
        raise AbstractionError('mount tilt must be finite')
    for key in ('length_mm', 'width_mm'):
        _positive(hand['palm'][key], 'palm ' + key)
    if hand['reference_finger'] not in hand['fingers']:
        raise AbstractionError('reference_finger must name a defined finger')
    for key in SEGMENTS:
        _positive(hand['phalanx_widths_mm'][key], key + ' width')
    for finger in hand['fingers'].values():
        for key in SEGMENTS:
            _positive(finger['phalanx_lengths_mm'][key], key + ' length')
        for key in JOINTS:
            _positive(finger['joint_flexion_max_deg'][key], key + ' flexion', True)
    actuator = data['vibration_actuator']
    if actuator['mount_attachment'] != attachment['id']:
        raise AbstractionError('actuator mount must use the same R4 definition')
    if data['analysis']['reference_motion']['mapping'] != 'linear_progress_over_solved_core_sweep':
        raise AbstractionError('unsupported reference-motion mapping')
    _positive(data['analysis']['plot']['normal_indicator_length_mm'], 'normal indicator length')
    fraction = data['analysis']['plot']['pose_fraction']
    if not isinstance(fraction, (int, float)) or not 0 <= fraction <= 1:
        raise AbstractionError('plot pose fraction must be within [0, 1]')


def hand_geometry(data: dict[str, Any], finger: str, progress: float) -> dict[str, Any]:
    if not math.isfinite(progress) or not 0 <= progress <= 1:
        raise ValueError('progress must be within [0, 1]')
    hand = data['hand']; target = hand['fingers'][finger]
    angles = -np.radians(np.cumsum([target['joint_flexion_max_deg'][j] * progress for j in JOINTS]))
    joints = [np.array([0., -hand['mount']['dorsal_clearance_mm']], dtype=float)]
    for key, angle in zip(SEGMENTS, angles):
        joints.append(joints[-1] + target['phalanx_lengths_mm'][key] * np.array([math.cos(angle), math.sin(angle)]))
    tangent = np.array([math.cos(angles[-1]), math.sin(angles[-1])])
    dorsal_normal = np.array([-tangent[1], tangent[0]])
    a = data['distal_attachment']; width = hand['phalanx_widths_mm'][a['phalanx']]
    upper_site = joints[-2] + a['longitudinal_fraction'] * (joints[-1] - joints[-2])
    contact = upper_site - (width + a['surface_offset_mm']) * dorsal_normal
    return {'joints': joints, 'headings': angles, 'tangent': tangent,
            'dorsal_normal': dorsal_normal, 'contact': contact}


def interface_metrics(data: dict[str, Any], geometry: dict[str, Any], h: np.ndarray) -> dict[str, Any]:
    a = data['distal_attachment']; rod = np.asarray(h) - geometry['contact']
    distance = float(np.linalg.norm(rod))
    tangent_error = float(rod @ geometry['tangent'])
    deviation = (90. if distance <= 1e-12 else math.degrees(math.asin(min(1., abs(tangent_error) / distance))))
    length_error = abs(distance - a['rod_length_mm'])
    normal_pass = distance > 1e-12 and deviation <= a['alignment']['tolerance_deg']
    closure_pass = length_error <= a['closure_tolerance_mm']
    return {'rod_length_mm': distance, 'rod_closure_error_mm': length_error,
            'normal_deviation_deg': deviation, 'tangential_residual_mm': tangent_error,
            'normal_constraint_satisfied': normal_pass, 'rod_closure_satisfied': closure_pass,
            'interface_geometry_satisfied': normal_pass and closure_pass}


def crosses_distal_interior(data: dict[str, Any], geometry: dict[str, Any], h: np.ndarray) -> bool:
    """Clip HI against the distal rectangle, outside the local R4 exemption.

    This is an interface diagnostic only, not a complete collision certificate.
    """
    contact = geometry['contact']; delta = np.asarray(h) - contact
    length = float(np.linalg.norm(delta)); exclusion = data['distal_attachment']['allowed_contact_radius_mm']
    if length <= exclusion:
        return False
    start = contact + delta * exclusion / length
    tangent = geometry['tangent']; normal = geometry['dorsal_normal']; origin = geometry['joints'][-2]
    p = np.array([(start - origin) @ tangent, (start - origin) @ normal])
    v = np.array([(np.asarray(h) - start) @ tangent, (np.asarray(h) - start) @ normal])
    width = data['hand']['phalanx_widths_mm']['distal']
    distal_length = float(np.linalg.norm(geometry['joints'][-1] - origin))
    bounds = [(1e-9, distal_length - 1e-9), (-width + 1e-9, -1e-9)]
    lo, hi = 0., 1.
    for coordinate, velocity, (lower, upper) in zip(p, v, bounds):
        if abs(velocity) < 1e-12:
            if not lower < coordinate < upper:
                return False
        else:
            t0, t1 = sorted(((lower - coordinate) / velocity, (upper - coordinate) / velocity))
            lo, hi = max(lo, t0), min(hi, t1)
    return bool(hi > lo)


def core_in_hand_frame(data: dict[str, Any], positions: dict[str, tuple[float, float]]) -> dict[str, np.ndarray]:
    mount = data['hand']['mount']; origin = np.asarray(positions[mount['mechanism_node']])
    actuator = data['actuators'][0]
    a = np.asarray(positions[actuator['joint']])
    heading = math.atan2(origin[1] - a[1], origin[0] - a[0])
    angle = -heading - math.radians(mount['ad_tilt_deg'])
    c, s = math.cos(angle), math.sin(angle)
    rotation = np.array([[c, -s], [s, c]])
    return {key: rotation @ (np.asarray(value) - origin) for key, value in positions.items()}


def analyze(data: dict[str, Any], fingers: tuple[str, ...] | None = None):
    validate_definition(data)
    selected = tuple(data['hand']['fingers']) if fingers is None else fingers
    if not selected or any(f not in data['hand']['fingers'] for f in selected):
        raise ValueError('select at least one defined finger')
    config = data['analysis']['workspace_sweep']
    sweep = sweep_workspace(data, q_min=config['q_min_deg'], q_max=config['q_max_deg'], steps=config['steps'])
    if not sweep.poses:
        raise ValueError('the inherited core has no solved poses')
    frames = [core_in_hand_frame(data, p.positions) for p in sweep.poses]
    qs = [p.q_deg for p in sweep.poses]; span = qs[-1] - qs[0]
    rows = []; samples = {}
    for finger in selected:
        samples[finger] = []
        for pose, positions in zip(sweep.poses, frames):
            progress = (pose.q_deg - qs[0]) / span if span else 0.
            geometry = hand_geometry(data, finger, progress)
            h = positions[data['distal_attachment']['mechanism_node']]
            metrics = interface_metrics(data, geometry, h)
            row = {'finger': finger, 'q_deg': pose.q_deg, 'reference_progress': progress,
                   'h_x_mm': float(h[0]), 'h_y_mm': float(h[1]),
                   'r4_i_x_mm': float(geometry['contact'][0]), 'r4_i_y_mm': float(geometry['contact'][1]),
                   **metrics, 'straight_HI_crosses_distal_interior': crosses_distal_interior(data, geometry, h)}
            rows.append(row); samples[finger].append((positions, geometry, row))
    complete = math.isclose(qs[-1], config['q_max_deg'], abs_tol=1e-8)
    summary = {'mechanism': data['mechanism']['id'], 'status': 'unoptimized_interface_seed',
               'attachment': {'id': data['distal_attachment']['id'], 'alias': data['distal_attachment']['alias'],
                              'surface': data['distal_attachment']['surface'], 'phalanx': data['distal_attachment']['phalanx']},
               'core_geometry_relocated': False, 'hand_definition': data['hand']['definition'],
               'orientation_enforcement': data['distal_attachment']['orientation_enforcement'],
               'reference_motion': data['analysis']['reference_motion'],
               'requested_q_range_deg': [config['q_min_deg'], config['q_max_deg']],
               'solved_q_range_deg': [qs[0], qs[-1]], 'core_completed_requested_range': complete,
               'full_collision_check_performed': False, 'force_equilibrium_solved': False,
               'actuator_envelope_defined': data['vibration_actuator']['envelope_dimensions_mm'] is not None,
               'fingers': {}}
    for finger in selected:
        subset = [r for r in rows if r['finger'] == finger]
        summary['fingers'][finger] = {'samples': len(subset),
            'maximum_rod_closure_error_mm': max(r['rod_closure_error_mm'] for r in subset),
            'maximum_normal_deviation_deg': max(r['normal_deviation_deg'] for r in subset),
            'all_interface_constraints_satisfied': all(r['interface_geometry_satisfied'] for r in subset),
            'poses_with_straight_HI_crossing_distal': sum(r['straight_HI_crosses_distal_interior'] for r in subset)}
    summary['reference_interface_checks_passed'] = complete and all(v['all_interface_constraints_satisfied'] and not v['poses_with_straight_HI_crossing_distal'] for v in summary['fingers'].values())
    summary['accepted_design'] = False  # Geometry alone does not establish a haptic design.
    return summary, rows, samples


def rendering_model(data: dict[str, Any], finger: str, geometry: dict[str, Any]) -> dict[str, Any]:
    """Adapt resolved YAML geometry to the shared renderer without storing duplicates."""
    result = copy.deepcopy(data)
    hand = data['hand']; mount = hand['mount']; attachment = data['distal_attachment']
    points = geometry['joints']
    joint_ids = ['hand_mcp', 'hand_pip', 'hand_dip', 'hand_tip']
    joints = [{'id': key, 'position_mm': point.tolist(), **({'node_index': i+1} if i < 3 else {})}
              for i, (key, point) in enumerate(zip(joint_ids, points))]
    wrist = [points[0][0]-hand['palm']['length_mm'], points[0][1]]
    joints += [{'id': 'hand_wrist_dorsal', 'position_mm': wrist},
               {'id': 'hand_distal_contact', 'position_mm': geometry['contact'].tolist(), 'attachment_index': 4}]
    result['human_hand_model'] = {
        'reference_finger': finger, 'joints': joints,
        'palm': {'id': 'palm', 'joints': ['hand_wrist_dorsal','hand_mcp'], **hand['palm']},
        'phalanges': [{'id': key+'_phalanx', 'joints': joint_ids[i:i+2],
                       'length_mm': hand['fingers'][finger]['phalanx_lengths_mm'][key],
                       'width_mm': hand['phalanx_widths_mm'][key]}
                      for i, key in enumerate(SEGMENTS)]}
    result['exoskeleton_attachments'] = [
        {'id': 'dorsal_input_mount', 'mechanism_node': mount['mechanism_node'],
         'hand_reference': 'hand_mcp', 'dorsal_clearance_mm': mount['dorsal_clearance_mm'],
         'ad_tilt_deg': mount['ad_tilt_deg']},
        {'id': 'distal_output_rod', 'mechanism_node': attachment['mechanism_node'],
         'hand_reference': 'hand_distal_contact', 'assumed_length_mm': attachment['rod_length_mm'],
         'closure_tolerance_mm': attachment['closure_tolerance_mm']}]
    return result


def draw_definition(data: dict[str, Any], samples: dict[str, list]):
    rendered = []
    for finger, poses in samples.items():
        index = round(data['analysis']['plot']['pose_fraction'] * (len(poses) - 1))
        positions, geometry, row = poses[index]
        figure, _ = draw_combined_abstraction(
            rendering_model(data, finger, geometry), physical_positions=positions,
            annotate_interfaces=False, title=f'Mechanism 3 — {finger} finger',
            footer='Dimensions in mm', interface_compatible=row['interface_geometry_satisfied'])
        figure.canvas.draw()
        rendered.append((finger, np.asarray(figure.canvas.buffer_rgba()).copy()))
        plt.close(figure)
    count = len(rendered); columns = min(2, count); row_count = math.ceil(count / columns)
    figure, axes = plt.subplots(row_count, columns, figsize=(11*columns, 6*row_count),
                                squeeze=False, layout='constrained')
    figure.patch.set_facecolor('white')
    for ax, (_, image) in zip(axes.flat, rendered):
        ax.imshow(image); ax.axis('off')
    for ax in list(axes.flat)[count:]:ax.set_visible(False)
    figure.suptitle('Mechanism 3', fontsize=20, fontweight='bold')
    return figure


def draw_checks(data: dict[str, Any], rows: list[dict]):
    figure, axes = plt.subplots(2, 1, figsize=(10, 7), layout='constrained')
    for finger in dict.fromkeys(r['finger'] for r in rows):
        subset = [r for r in rows if r['finger'] == finger]
        qs = [r['q_deg'] for r in subset]
        axes[0].plot(qs, [r['normal_deviation_deg'] for r in subset], label=finger)
        axes[1].plot(qs, [r['rod_closure_error_mm'] for r in subset], label=finger)
    a = data['distal_attachment']
    axes[0].axhline(a['alignment']['tolerance_deg'], color='black', ls=':', label='required tolerance')
    axes[1].axhline(a['closure_tolerance_mm'], color='black', ls=':', label='required tolerance')
    axes[0].set_ylabel('HI deviation from normal [deg]'); axes[1].set_ylabel('HI length closure error [mm]')
    for ax in axes:
        ax.set_xlabel('Motor input q [deg]'); ax.grid(alpha=.15); ax.legend()
    figure.suptitle('Mechanism 3 · inherited geometry vs required interface\nPrescribed reference curl; no passive-hand or force solution')
    return figure


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('definition', type=Path)
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--finger', action='append')
    args = parser.parse_args()
    path = args.definition.resolve(); data = load_definition(path)
    summary, rows, samples = analyze(data, tuple(args.finger) if args.finger else None)
    out = args.output_dir.resolve() if args.output_dir else path.parent/data['analysis']['output_directory']
    out.mkdir(parents=True, exist_ok=True)
    with (out/'samples.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    (out/'summary.yaml').write_text(yaml.safe_dump(summary, sort_keys=False))
    for name, figure in [('abstraction.png', draw_definition(data, samples)), ('constraint_report.png', draw_checks(data, rows))]:
        figure.savefig(out/name, dpi=160); plt.close(figure)
    print(yaml.safe_dump(summary, sort_keys=False))
    print(f'Analysis written to {out}')


if __name__ == '__main__':main()
