#!/usr/bin/env python3
"""Draw original/current geometry and animate the change of grounded body."""
from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.colors import to_rgba
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Polygon, FancyBboxPatch, Patch
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/analysis'))
from workspace_sweep import sweep_workspace

MAP = {'R01': 'a', 'P0': 'b', 'B2': 'c', 'R12': 'd',
       'A1': 'e', 'C3': 'f', 'R23': 'g', 'T3': 'h'}
# The same color means the same connected body in both mechanisms.
BODIES = {
    'base': ('a', 'b'),
    'link1': ('a', 'd', 'e'),
    'link2': ('d', 'c', 'g'),
    'link3': ('g', 'f', 'h'),
    'rod1': ('b', 'c'),
    'rod2': ('e', 'f'),
}
COLORS = {'base': '#2563eb', 'link1': '#64748b', 'link2': '#059669',
          'link3': '#dc2626', 'rod1': '#8b5cf6', 'rod2': '#d97706'}
LEGENDS = {'base': 'AB · Base / crank', 'link1': 'ADE · Link 1 / ground',
           'link2': 'CDG · Link 2 / central body', 'link3': 'FGH · Link 3 / output body',
           'rod1': 'BC · first coupler', 'rod2': 'EF · second coupler'}
ORIGINAL_BODIES = {
    'base': ('R01', 'P0'), 'link1': ('R01', 'R12', 'A1'),
    'link2': ('R12', 'B2', 'R23'), 'link3': ('R23', 'C3', 'T3'),
    'rod1': ('P0', 'B2'), 'rod2': ('A1', 'C3'),
}
CURRENT_IDS = {'base': 'input_crank', 'link1': 'ground',
               'link2': 'central_body', 'link3': 'distal_body',
               'rod1': 'loop_1_coupler', 'rod2': 'link_ef'}
OFFSETS_1 = {'a': (-20, 17), 'b': (-5, -24), 'c': (18, -24), 'd': (-13, -27),
             'e': (-3, 21), 'f': (6, -25), 'g': (7, 21), 'h': (15, 15)}
OFFSETS_2 = {'a': (-18, 12), 'b': (-10, 15), 'c': (17, 15), 'd': (-12, -20),
             'e': (11, 12), 'f': (12, 12), 'g': (-3, 16), 'h': (14, 11)}


def original_geometry(parameters):
    def rotate(point, degrees):
        angle = np.deg2rad(degrees)
        rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        return rotation @ np.asarray(point)

    p = parameters
    a = np.asarray(p['r01'], dtype=float)
    d = a + rotate((p['link_1_length'], 0), p['link_1_angle_deg'])
    g = d + rotate((p['link_2_length'], 0), p['link_2_angle_deg'])
    points = {'a': a, 'b': a + np.asarray(p['p0_on_base']), 'd': d, 'g': g,
              'e': a + rotate(p['a1_on_link_1'], p['link_1_angle_deg']),
              'c': d + rotate(p['b2_on_link_2'], p['link_2_angle_deg']),
              'f': g + rotate(p['c3_on_link_3'], p['link_3_angle_deg']),
              'h': g + rotate((p['link_3_length'], 0), p['link_3_angle_deg'])}
    # A rigid 180-degree display rotation makes both fingertips point right.
    return {key: -(value - a) for key, value in points.items()}, -np.asarray(p['base_vertex_on_base'])


def check_connectivity(document):
    bodies = {body['id']: set(body['nodes']) for body in document['bodies']}
    for key, original_nodes in ORIGINAL_BODIES.items():
        assert {MAP[n] for n in original_nodes} == bodies[CURRENT_IDS[key]], key
    expected_joints = {
        node: {CURRENT_IDS[key] for key, nodes in BODIES.items() if node in nodes}
        for node in 'abcdefg'
    }
    actual_joints = {j['node']: set(j['bodies']) for j in document['joints']}
    assert expected_joints == actual_joints, 'The revolute-joint incidence does not match'


def draw_bodies(axis, points, fixed, base_vertex=None):
    for key in ('rod1', 'rod2', 'base', 'link1', 'link2', 'link3'):
        nodes = BODIES[key]
        poly = np.array([points[n] for n in nodes])
        if key == 'base' and base_vertex is not None:
            poly = np.array([points['a'], points['b'], base_vertex])
        color = COLORS[key]
        if len(poly) == 2:
            axis.plot(*poly.T, color=color, lw=4, solid_capstyle='round', zorder=4)
        else:
            axis.add_patch(Polygon(poly, closed=True, facecolor=to_rgba(color, .16),
                edgecolor=color, lw=2, hatch='///' if key == fixed else None, zorder=3))
    fixed_nodes = set(BODIES[fixed])
    for node in 'abcdefg':
        axis.add_patch(Circle(points[node], .75, facecolor='#0f172a' if node in fixed_nodes else 'white',
                              edgecolor='#0f172a', lw=1.1, zorder=7))
    axis.plot(*points['h'], marker='D', ms=5, mfc='white', mec=COLORS['link3'], zorder=7)


def label_nodes(axis, points, original=False):
    for node, offset in (OFFSETS_1 if original else OFFSETS_2).items():
        label = node.upper()
        axis.annotate(label, points[node], xytext=offset, textcoords='offset points',
            ha='center', va='center', fontsize=9, color='#243246',
            bbox=dict(boxstyle='round,pad=.15', fc='white', ec='none', alpha=.9),
            arrowprops=dict(arrowstyle='-', lw=.6, color='#94a3b8'), zorder=9)


def motor_marker(axis, point):
    axis.add_patch(Circle(point, 2.5, fill=False, edgecolor='#0f172a', lw=1.3, zorder=6))


def draw_human_finger(axis, points, document):
    # Straight initial index geometry, upper surface convention from the V8 model.
    target = document['finger_analysis_targets'][0]
    lengths = list(target['phalanx_lengths_mm'].values())
    widths = [p['width_mm'] for p in document['human_hand_model']['phalanges']]
    mount = next(a for a in document['exoskeleton_attachments'] if a['id']=='dorsal_input_mount')
    surface_y = -float(mount['dorsal_clearance_mm'])
    joints = np.r_[0., np.cumsum(lengths)]
    for start, length, width in zip(joints[:-1], lengths, widths):
        axis.add_patch(FancyBboxPatch((start, surface_y-width), length, width,
            boxstyle=f'round,pad=0,rounding_size={width/2}', facecolor='#e2e8f0',
            edgecolor='#94a3b8', lw=1, zorder=0))
    axis.plot(joints, [surface_y]*4, color='#94a3b8', ls=':', lw=1)
    contact = np.array([(joints[2]+joints[3])/2, surface_y])
    axis.plot([points['h'][0], contact[0]], [points['h'][1], contact[1]], color='#0f172a', lw=2, zorder=6)
    axis.plot(*contact, 'o', ms=4, color='#0f172a', zorder=8)
    axis.annotate('R4', contact, xytext=(24, -4), textcoords='offset points', fontsize=9,
        arrowprops=dict(arrowstyle='-', lw=.6, color='#64748b'))
    rod = next(a for a in document['exoskeleton_attachments'] if a['id']=='distal_output_rod')
    axis.annotate(f"HR4 = {rod['assumed_length_mm']:g} mm", (points['h']+contact)/2, xytext=(32, -40),
        textcoords='offset points', fontsize=10, ha='center',
        arrowprops=dict(arrowstyle='-', lw=.8, color='#0f172a'))


def setup_axis(axis, bounds):
    axis.set_xlim(*bounds[0]); axis.set_ylim(*bounds[1]); axis.set_aspect('equal')
    axis.set_xlabel('x (mm)', fontsize=9); axis.set_ylabel('y (mm)', fontsize=9)
    axis.grid(alpha=.12); axis.tick_params(labelsize=8)
    axis.spines[['top', 'right']].set_visible(False)


def static_comparison(output, original, base_vertex, current, document):
    fig = plt.figure(figsize=(15, 9.2), facecolor='white')
    grid = fig.add_gridspec(2, 2, height_ratios=[2.5, 1.45], left=.055, right=.97,
                           top=.77, bottom=.08, wspace=.16, hspace=.30)
    left = fig.add_subplot(grid[0, 0]); right = fig.add_subplot(grid[0, 1])
    bounds = ((-46, 105), (-36, 61))
    for axis in (left, right): setup_axis(axis, bounds)
    draw_bodies(left, original, 'base', base_vertex); label_nodes(left, original, True)
    draw_bodies(right, current, 'link1'); label_nodes(right, current)
    motor_marker(left, original['a']); motor_marker(right, current['a'])
    draw_human_finger(right, current, document)
    left.set_title('MECHA1  ·  original nominal finger\nFixed: AB (original Base)', loc='left', fontsize=13, fontweight='bold', pad=16)
    right.set_title('MECHA2  ·  V8 index, straight start\nFixed: frame ADE', loc='left', fontsize=13, fontweight='bold', pad=16)
    left.text(.02, .92, 'Hatched plate + black joints = fixed body', transform=left.transAxes, fontsize=9, color='#475569')

    table_axis = fig.add_subplot(grid[1, :]); table_axis.axis('off')
    lengths = {row['id']: row['value'] for row in document['dimensions']}
    rows = [
        ['Fixed body', 'Original Base / AB correspondence', 'Original Link 1 / ADE correspondence'],
        ['What rotates at the motor?', 'Link 1 moves relative to fixed Base', 'AB moves relative to fixed ADE'],
        ['Finger motion', 'Links 1, 2, 3 form the serial finger', 'FGH drives a separate human finger via HR4'],
        ['Mapped serial spans', 'AD / DG / GH\n40 / 24 / 20 mm',
         f"AD / DG / GH\n{lengths['L_ad']:.2f} / {lengths['L_dg']:.2f} / {lengths['L_gh']:.2f} mm"],
        ['Bare linkage topology', '6 bodies · 7 revolute joints · 2 loops · 1 DOF',
         '6 bodies · 7 revolute joints · 2 loops · 1 DOF'],
    ]
    table = table_axis.table(cellText=rows, colLabels=['Difference', 'Mecha1', 'Mecha2'],
        colWidths=[.19, .405, .405], loc='center', cellLoc='left', colLoc='left')
    table.auto_set_font_size(False); table.set_fontsize(9.8)
    for (row, col), cell in table.get_celld().items():
        cell.set_edgecolor('#e2e8f0'); cell.PAD=.04
        cell.set_height(.16 if row != 4 else .24)
        if row == 0: cell.set_facecolor('#e8edf5'); cell.set_text_props(weight='bold')
        elif row % 2: cell.set_facecolor('#f8fafc')
    fig.suptitle('Mecha1 vs Mecha2', x=.055, y=.98, ha='left', fontsize=23, fontweight='bold', color='#0f172a')
    fig.text(.055, .925, 'Same link–joint connectivity; different fixed body, dimensions and finger interface.', fontsize=12, color='#475569')
    handles = [Patch(fc=to_rgba(COLORS[k], .18), ec=COLORS[k], label=LEGENDS[k]) for k in BODIES]
    fig.legend(handles=handles, loc='upper center', bbox_to_anchor=(.54, .905), ncol=3, frameon=False, fontsize=9, handlelength=1.5, columnspacing=1.5)
    fig.text(.055, .022, 'Original geometry is rotated 180° for display. Both panels use the same millimetre scale; colors show body correspondence, not equal dimensions.', fontsize=9, color='#64748b')
    fig.savefig(output/'comparison.png', dpi=160); fig.savefig(output/'comparison.svg'); plt.close(fig)
    vector = output/'comparison.svg'
    vector.write_text('\n'.join(line.rstrip() for line in vector.read_text().splitlines())+'\n')


def reground(points, initial):
    """Keep AB fixed by a rigid transform; do not alter any mechanism dimension."""
    initial_vector = initial['b'] - initial['a']
    vector = points['b'] - points['a']
    angle = np.arctan2(initial_vector[1], initial_vector[0]) - np.arctan2(vector[1], vector[0])
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    return {node: initial['a'] + rotation @ (point - points['a']) for node, point in points.items()}


def grounding_animation(output, document, frames):
    schedule = document['optimization_provenance']['prescribed_input_schedule_deg']
    values = np.asarray(schedule)[np.linspace(0, len(schedule)-1, frames).round().astype(int)]
    poses = sweep_workspace(document, q_values_deg=values).poses
    assert len(poses) == len(values), 'Comparison sweep failed to assemble'
    right = [{node: np.array(point) for node, point in p.positions.items()} for p in poses]
    left = [reground(points, right[0]) for points in right]
    edges = [tuple(row['nodes']) for row in document['dimensions']]
    max_length_error = max(abs(np.linalg.norm(one[a]-one[b])-np.linalg.norm(two[a]-two[b]))
        for one, two in zip(left, right) for a, b in edges)
    fixed_error = max(np.linalg.norm(points[node]-left[0][node]) for points in left for node in ('a', 'b'))
    assert max_length_error < 1e-8 and fixed_error < 1e-8
    report = {'frames_forward': len(poses), 'maximum_reframing_length_error_mm': float(max_length_error),
              'maximum_AB_fixed_point_motion_mm': float(fixed_error),
              'scope': 'Same V8 index dimensions on both sides; isolates grounding only. Left is not original Mecha1 geometry.'}
    (output/'grounding_check.yaml').write_text(yaml.safe_dump(report, sort_keys=False))
    all_points = np.concatenate([np.array(list(p.values())) for p in left+right])
    low, high = all_points.min(axis=0)-17, all_points.max(axis=0)+17
    bounds = ((low[0], high[0]), (low[1], high[1]))
    fig, axes = plt.subplots(1, 2, figsize=(13, 6), facecolor='white')
    fig.subplots_adjust(left=.06, right=.97, top=.78, bottom=.17, wspace=.18)
    timeline = list(range(len(poses))) + list(range(len(poses)-2, 0, -1))
    def draw(frame):
        i = timeline[frame]
        for axis, points, fixed in zip(axes, (left[i], right[i]), ('base', 'link1')):
            axis.clear(); setup_axis(axis, bounds); draw_bodies(axis, points, fixed)
            motor_marker(axis, points['a'])
            for node, offset in {'a': (-12,-15), 'b': (-10,14), 'c': (-5,25), 'd': (-16,-12), 'e': (18,10), 'f': (10,-12), 'g': (-8,12), 'h': (9,-3)}.items():
                axis.annotate(node.upper(), points[node], xytext=offset, textcoords='offset points', fontsize=9,
                    bbox=dict(fc='white', ec='none', pad=.5, alpha=.85),
                    arrowprops=dict(arrowstyle='-', color='#94a3b8', lw=.5))
        axes[0].set_title('MECHA1 grounding: AB fixed\nADE moves', loc='left', fontsize=12, fontweight='bold')
        axes[1].set_title('MECHA2 grounding: ADE fixed\nAB moves', loc='left', fontsize=12, fontweight='bold')
        fig.suptitle('Change only the fixed body', x=.06, y=.97, ha='left', fontsize=21, fontweight='bold')
        # A persistent text is updated rather than accumulating per animation frame.
        progress_text.set_text(f'Same V8 index dimensions in both panels  ·  relative motor travel {poses[i].q_deg:.1f}°')
    progress_text = fig.text(.06, .87, '', fontsize=11, color='#475569')
    handles = [Line2D([0], [0], color=COLORS[k], lw=3, label=LEGENDS[k]) for k in BODIES]
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5, .045), ncol=3, frameon=False, fontsize=9)
    fig.text(.06, .015, 'This animation isolates kinematic inversion. The actual original geometry is shown in comparison.png.', fontsize=9, color='#64748b')
    animation = FuncAnimation(fig, draw, frames=len(timeline), interval=125, blit=False)
    animation.save(output/'grounding_comparison.gif', writer=PillowWriter(fps=8), dpi=90)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=ROOT/'reference/comparison')
    parser.add_argument('--frames', type=int, default=32)
    args = parser.parse_args()
    if args.frames < 3: parser.error('--frames must be at least three')
    output = args.output_dir.resolve(); output.mkdir(parents=True, exist_ok=True)
    nominal = yaml.safe_load((ROOT/'reference/mechanism1/nominal_geometry.yaml').read_text())
    document = yaml.safe_load((ROOT/'designs/mechanism_2/candidates/V8/index/mechanism.yaml').read_text())
    check_connectivity(document)
    original, base_vertex = original_geometry(nominal['parameters'])
    current = {node['id']: np.array(node['initial_position_mm']) for node in document['nodes']}
    static_comparison(output, original, base_vertex, current, document)
    grounding_animation(output, document, args.frames)
    with (output/'joint_correspondence.csv').open('w', newline='') as stream:
        writer=csv.writer(stream, lineterminator='\n'); writer.writerow(['mecha1','mecha2','role'])
        writer.writerows((old, new.upper(), 'output reference' if new=='h' else 'revolute joint') for old,new in MAP.items())
    (output/'README.md').write_text('''# Mecha1 / Mecha2 comparison

`comparison.png` and `.svg` compare original nominal Mecha1 against the current
V8 index geometry at its straight start, at the same millimetre scale. Mecha1 is
rotated 180 degrees for display. Both mechanisms use the same A–H node labels;
the original names are retained only in the mapping table. Body colors are
matched by connectivity.

`grounding_comparison.gif` uses V8 dimensions on BOTH sides to isolate the change
of fixed body. It does not simulate the original Mecha1 dimensions. The left
holds AB fixed and lets ADE move; the right holds ADE fixed and lets AB move.
The seven-joint, six-body core has one planar DOF in either case. The H reference
is not counted as an eighth core revolute joint; HR4 and the human finger are
external to that core count.

Original-to-current mapping:

| Original | Current |
|---|---|
| Base (R01,P0) | AB |
| Link 1 (R01,R12,A1) | ADE |
| Link 2 (R12,B2,R23) | CDG |
| Link 3 (R23,C3,T3) | FGH |
| Rod P0–B2 | BC |
| Rod A1–C3 | EF |

The graph equivalence is checked against every body membership and joint
incidence in the current definition. Reframing preserves all linkage distances
and fixes both AB points, checked to below 1e-8 mm; see `grounding_check.yaml`.
The geometries and the original source images are separate evidence. Matching
connectivity does not establish a historical design decision or identical
motion/force transmission.

Regenerate with the project environment active:

```bash
python tools/compare_mechanisms.py
```
''')
    print(f'Comparison written to {output}')


if __name__ == '__main__':
    main()
