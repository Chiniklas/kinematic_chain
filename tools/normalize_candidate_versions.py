#!/usr/bin/env python3
"""Rebuild retained candidates using the same input/output/analysis contract as runs."""
from __future__ import annotations
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys

import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'src/analysis'),str(ROOT/'tools')]
from candidate_io import write_outputs, write_yaml, analysis_status
from run import run_analysis
from workspace_sweep import DistanceConstraintSolver
from plot_combined_abstraction import apply_finger_objective

CANDIDATES=ROOT/'designs/mechanism_2/candidates'
ARCHIVE=CANDIDATES/'_archive'
VERSIONS=yaml.safe_load((Path(__file__).with_name('candidate_versions.yaml')).read_text())['versions']


def read_record(path):
    return json.loads(path.read_text()) if path.suffix=='.json' else yaml.safe_load(path.read_text())


def recorded_result(source):
    for name in ['candidate.yaml','result.json']:
        path=source.parent/name
        if path.is_file() and path!=source:return read_record(path)
    record = read_record(source)
    return {'status': record.get('status', record.get('mechanism', {}).get('status', 'historical_record')),
            'recorded_constraint_results': record.get('optimization_provenance', {}),
            'optimizer_record_available':False}


def reconstruct_initial_pose(template, lengths, phase_deg):
    """Recover a recorded starting assembly without any optimization dependency."""
    data = copy.deepcopy(template)
    original = {node['id']: node['initial_position_mm'] for node in data['nodes']}
    origin = np.asarray(original['d'])
    ad = lengths['L_ad']
    ex = (lengths['L_ae']**2 - lengths['L_de']**2 - ad**2) / (2*ad)
    ey_squared = lengths['L_de']**2 - ex**2
    if ey_squared < 0:
        raise ValueError('Recorded ground triangle cannot assemble')
    fixed = {'a': [-ad, 0.], 'b': [-ad, lengths['L_ab']],
             'd': [0., 0.], 'e': [ex, math.sqrt(ey_squared)]}
    for node in data['nodes']:
        node['initial_position_mm'] = fixed.get(
            node['id'], (np.asarray(original[node['id']]) - origin).tolist())
    for dimension in data['dimensions']:
        dimension['value'] = lengths[dimension['id']]
    data.setdefault('analysis', {}).setdefault('workspace_sweep', {}).update(
        solver_tolerance_mm=1e-10, max_iterations=200)
    solver = DistanceConstraintSolver(data)
    pose = solver.solve(0., solver.initial)
    if pose is None:
        raise ValueError('Recorded canonical assembly cannot close')
    # Continuation from zero preserves the recorded branch for either phase sign.
    steps = max(2, math.ceil(abs(phase_deg)/.25)+1)
    for angle in np.linspace(0., phase_deg, steps)[1:]:
        pose = solver.solve(float(angle), pose.positions)
        if pose is None:
            raise ValueError('Recorded installed-phase assembly cannot close')
    return pose.positions

def v5_mechanism(finger,parameters,result):
    """Materialize saved V5 lengths and phase, preserving its recorded motion."""
    data=read_record(ARCHIVE/f'ring_little_reoptimization/input_snapshot/{finger}/mechanism.yaml')
    lengths=parameters['lengths_mm'];phase=parameters['phase_deg']
    positions = reconstruct_initial_pose(data, lengths, phase)
    for node in data['nodes']:
        point=np.asarray(positions[node['id']]);node['initial_position_mm']=point.tolist();node['layout']=(point/14).tolist()
    for dimension in data['dimensions']:dimension['value']=lengths[dimension['id']]
    for attachment in data['exoskeleton_attachments']:
        if attachment['id']=='distal_output_rod':attachment['assumed_length_mm']=lengths['L_tip_rod']
        if attachment['id']=='dorsal_input_mount':attachment['input_phase_deg']=phase
    selected=result['selected']['evaluation'];key=next(iter(selected['input_schedules_deg']))
    data['mechanism']['id']=f'mechanism_2_{finger}_V5'
    target = next(row for row in data['finger_analysis_targets'] if row['objective']['finger']==finger)
    target['phalanx_lengths_mm'] = parameters['phalanx_lengths_mm']
    target['joint_flexion_ranges_deg'] = parameters['joint_flexion_ranges_deg']
    data = apply_finger_objective(data, target)
    data['finger_analysis_targets']=[target]
    data['optimization_provenance']={
        'prescribed_input_schedule_deg':selected['input_schedules_deg'][key],
        'passive_hand_progress_schedule':selected['hand_progress_schedules'][key],
        'terminal_input_deg':selected['input_schedules_deg'][key][-1],
        'collision_evaluation_poses':len(selected['input_schedules_deg'][key]),
        'intended_workspace_mapping':'crank_driven_passive_monotone_hand_curl',
        'rod_closure_tolerance_mm':.1,
        **{k:selected[k] for k in ['collision_free','rod_closure_feasible','hand_motion_feasible','minimum_clearance_mm']}}
    return data


def native_analysis(folder,source,record,spec):
    root=folder/'analysis'
    preview=ARCHIVE/spec.get('preview',spec.get('preview_from_motion',''))
    if preview.is_file() and preview.suffix.lower() in ['.png','.jpg']:
        (root/'abstraction').mkdir(parents=True,exist_ok=True)
        shutil.copyfile(preview,root/'abstraction/preview.png')
    motion=ARCHIVE/spec['motion'] if 'motion' in spec else None
    if motion and motion.is_file():shutil.copyfile(motion,root/'abstraction/motion.gif')
    analysis_status(root,'abstraction','archived_preview','Native thumb geometry; archived preview retained, not relabeled as a newly evaluated planar abstraction.')
    if 'validation' in record:
        write_yaml(root/'workspace/summary.yaml',record['validation'])
    else:
        for name in ['kinematic_validation.json','motion.csv']:
            path=source.parent/name
            if path.exists():
                (root/'workspace').mkdir(parents=True,exist_ok=True)
                if path.suffix=='.json':write_yaml(root/'workspace/summary.yaml',read_record(path))
                else:(root/'workspace/samples.csv').write_text(path.read_text())
    analysis_status(root,'workspace','archived_validation','Historical specialized thumb evaluator; preserved recorded results, not rerun by the planar finger solver.')
    analysis_status(root,'torque','not_evaluated','No validated mass/load model or torque result is available for this thumb candidate.')


def build_version(spec):
    destination=CANDIDATES/spec['version']
    # Only generated version bundles are replaced; never alter archival sources.
    if destination.exists():shutil.rmtree(destination)
    destination.mkdir(parents=True)
    entries={}
    for finger,(relative,format_) in spec['fingers'].items():
        source=ARCHIVE/relative;record=read_record(source);result=recorded_result(source)
        if format_=='yaml':mechanism=copy.deepcopy(record)
        elif spec['version']=='V5':mechanism=v5_mechanism(finger,record,result)
        else:
            mechanism={'schema_version':1,'definition_format':'archived_native_parameters',
                       'mechanism':{'id':f'mechanism_2_{finger}_{spec["version"]}','name':spec['title']},
                       'parameters':record}
            result={'status':record.get('status','historical_record'),'validation':record.get('validation',{}),
                    'optimizer_record_available':False}
        inputs={'availability':'historical_partial',
                'source':{'path':str(source.relative_to(ROOT)),'sha256':hashlib.sha256(source.read_bytes()).hexdigest()},
                'note':'Original optimization inputs are recorded only where present; missing inputs are not inferred from the final geometry.'}
        for key in ['initialization','initial_candidate_variables','input','bounds','objectives','baseline_values','variable_ids']:
            if key in result:inputs[key]=result[key]
        folder=destination/finger
        snapshot=ARCHIVE/'ring_little_reoptimization/input_snapshot'/finger if spec['version']=='V5' else None
        initial=read_record(snapshot/'mechanism.yaml') if snapshot else None
        write_outputs(folder,mechanism,result,inputs,initial)
        seed = source.parent/'seed_parameters.json'
        if seed.is_file():
            write_yaml(folder/'input/seed.yaml', read_record(seed))
            inputs['available_seed']='seed.yaml'
            write_yaml(folder/'input/configuration.yaml', inputs)
        if snapshot:
            for name in ['objectives.yaml','optimizable_variables.yaml',finger+'.yaml']:
                if (snapshot/name).is_file():(folder/'input'/name).write_text((snapshot/name).read_text())
            inputs['availability']='frozen_input_snapshot';write_yaml(folder/'input/configuration.yaml',inputs)
        if mechanism.get('definition_format')=='archived_native_parameters':native_analysis(folder,source,record,spec)
        else:
            run_analysis(folder/'mechanism.yaml',folder/'analysis',(finger,))
            if len(spec['fingers'])==1 and 'motion' in spec:
                shutil.copyfile(ARCHIVE/spec['motion'],folder/'analysis/abstraction/motion.gif')
        entries[finger]={'definition':f'{finger}/mechanism.yaml','input':f'{finger}/input',
                        'output':f'{finger}/output','analysis':f'{finger}/analysis'}
    write_yaml(destination/'manifest.yaml',{k:spec[k] for k in ['version','date','title','status']}|{'candidates':entries})
    print(f'Built {spec["version"]}: {", ".join(entries)}',flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--version',action='append')
    args=parser.parse_args();selected=set(args.version or [s['version'] for s in VERSIONS])
    if selected-{s['version'] for s in VERSIONS}:parser.error('unknown version')
    for spec in VERSIONS:
        if spec['version'] in selected:build_version(spec)


if __name__=='__main__':main()
