"""One candidate record: frozen inputs, mechanism definition, outputs, analysis."""
from __future__ import annotations

import csv
import hashlib
from pathlib import Path
from typing import Any
import yaml


def write_yaml(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(value, sort_keys=False, allow_unicode=True, width=100))


def file_record(path: Path) -> dict:
    content = path.read_bytes()
    return {'path': str(path), 'sha256': hashlib.sha256(content).hexdigest()}


def link_lengths(mechanism: dict) -> dict[str, float]:
    if 'dimensions' in mechanism:
        result = {r['id']: float(r['value']) for r in mechanism['dimensions'] if r.get('value') is not None}
        rod = next((r for r in mechanism.get('exoskeleton_attachments', []) if r['id'] == 'distal_output_rod'), None)
        if rod:result['L_tip_rod'] = float(rod['assumed_length_mm'])
        if 'distal_attachment' in mechanism:result['L_tip_rod'] = float(mechanism['distal_attachment']['rod_length_mm'])
        return result
    return {k:float(v) for k,v in mechanism['parameters'].get('lengths_mm', mechanism['parameters'].get('lengths', {})).items()}


def write_outputs(directory: Path, mechanism: dict, result: dict, inputs: dict,
                  initial_mechanism: dict | None = None) -> None:
    """Export derived dimensions without changing recorded geometry or acceptance."""
    directory.mkdir(parents=True, exist_ok=True)
    write_yaml(directory/'mechanism.yaml', mechanism)
    write_yaml(directory/'input/configuration.yaml', inputs)
    if initial_mechanism is not None:write_yaml(directory/'input/mechanism.yaml', initial_mechanism)
    context = initial_mechanism or mechanism
    hand = context.get('human_hand_model', context.get('parameters', {}).get('human'))
    if hand:
        write_yaml(directory/'input/hand.yaml', {'availability': 'frozen_starting_context' if initial_mechanism else 'context_from_retained_definition',
                   'model': hand, 'finger_targets': context.get('finger_analysis_targets', [])})
    write_yaml(directory/'output/result.yaml', result)
    lengths = link_lengths(mechanism)
    mount = next((a for a in mechanism.get('exoskeleton_attachments', []) if a['id']=='dorsal_input_mount'), {})
    parameters = {'units':'mm', 'link_lengths_mm':lengths}
    if mount:parameters['mount'] = mount
    motion = mechanism.get('optimization_provenance', result.get('motion_solution', {}))
    schedule = motion.get('prescribed_input_schedule_deg', [])
    if schedule:parameters['motor_input_range_deg'] = [schedule[0], schedule[-1]]
    parameters['recorded_motion'] = '../mechanism.yaml'
    write_yaml(directory/'output/parameters.yaml', parameters)
    with (directory/'output/link_lengths.csv').open('w',newline='') as stream:
        writer=csv.writer(stream, lineterminator="\n");writer.writerow(['dimension','length_mm','units'])
        writer.writerows((key,value,'mm') for key,value in lengths.items())


def analysis_status(directory: Path, kind: str, status: str, reason: str) -> None:
    write_yaml(directory/kind/'status.yaml', {'analysis':kind,'status':status,'reason':reason})
