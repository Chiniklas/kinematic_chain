#!/usr/bin/env python3
"""Single analysis entry point; all models write abstraction/workspace/torque."""
from __future__ import annotations
import argparse
from pathlib import Path
import sys
import matplotlib.pyplot as plt
import numpy as np
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from candidate_io import analysis_status, write_yaml
from mechanism_schema import DEFAULT_ABSTRACTION, load_abstraction
from mechanism_table import render_markdown, write_dimension_csv
from plot_linkage import draw_abstraction
from plot_combined_abstraction import apply_finger_objective, draw_combined_abstraction, finger_analysis_targets, compose_overview
from workspace_sweep import sweep_workspace, draw_workspace_report, write_workspace_csv
from combined_analysis import (analyze_combined, draw_combined_report, draw_finger_report,
                               write_combined_csv, write_summary)
from torque_analysis import analyze_torque, draw_torque_report, write_torque_csv


def save_figure(figure, path: Path):
    path.parent.mkdir(parents=True,exist_ok=True)
    figure.savefig(path,dpi=160,bbox_inches='tight',facecolor='white');plt.close(figure)


def run_analysis(definition: Path, output: Path | None = None, fingers: tuple[str,...] | None = None):
    definition=definition.resolve();raw=yaml.safe_load(definition.read_text())
    output=output or (definition.parent/raw['analysis']['output_directory'] if raw.get('mechanism',{}).get('id')=='mechanism_3' else definition.parent/'analysis')
    if raw.get('definition_format') == 'archived_native_parameters':
        for kind in ['abstraction','workspace','torque']:
            if not (output/kind/'status.yaml').exists():analysis_status(output,kind,'not_available','No compatible shared evaluator or archived report was supplied for this historical native model.')
        return output
    data=load_abstraction(definition)
    if data.get('finger_motion'):
        if data.get('optimization_provenance',{}).get('accepted') is False:
            write_yaml(output/'status.yaml',{'status':'rejected_motion','reason':'This finger-motion candidate did not pass acceptance.'})
            return output
        from finger_analysis import run_finger_analysis
        return run_finger_analysis([(data['finger_motion']['finger'],data)],output)
    provenance=data.get('optimization_provenance',{})
    if provenance and provenance.get('hand_motion_feasible') is False:
        for kind in ('abstraction','workspace','torque'):
            analysis_status(output,kind,'rejected_motion','The optimizer rejected this motion; no valid monotonic input sweep is available for analysis.')
        return output
    if data['mechanism']['id']=='mechanism_3':
        from mechanism3_analysis import load_definition, analyze, draw_definition, draw_checks
        data=load_definition(definition)
        summary,rows,samples=analyze(data,fingers)
        import csv
        (output/'workspace').mkdir(parents=True,exist_ok=True)
        with (output/'workspace/samples.csv').open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator="\n");writer.writeheader();writer.writerows(rows)
        write_yaml(output/'workspace/summary.yaml',summary)
        save_figure(draw_definition(data,samples),output/'abstraction/combined.png')
        save_figure(draw_checks(data,rows),output/'workspace/combined.png')
    elif data.get('human_hand_model'):
        available=finger_analysis_targets(data)
        selected=tuple(available) if fingers is None else fingers
        if not selected or any(f not in available for f in selected):raise ValueError('select a finger defined in the mechanism')
        combined=analyze_combined(data,fingers=selected)
        images=[]
        for name in selected:
            sized=apply_finger_objective(data,available[name])
            physical = {n['id']:n['initial_position_mm'] for n in sized['nodes']} if any(a.get('coordinate_frame')=='hand' for a in sized.get('exoskeleton_attachments',[])) else None
            figure,_=draw_combined_abstraction(sized,physical_positions=physical);figure.canvas.draw()
            images.append(np.asarray(figure.canvas.buffer_rgba()).copy());plt.close(figure)
        save_figure(compose_overview(images,data['mechanism']['name']),output/'abstraction/combined.png')
        save_figure(draw_combined_report(combined),output/'workspace/combined.png')
        write_combined_csv(output/'workspace/combined_samples.csv',combined)
        write_summary(output/'workspace/summary.yaml',combined)
        if len(selected)==1:
            save_figure(draw_finger_report(combined,combined.fingers[0]),output/'workspace/assembly.png')
        else:
            for finger in combined.fingers:
                save_figure(draw_finger_report(combined,finger),output/'workspace'/f'{finger.finger}.png')
    (output/'abstraction').mkdir(parents=True,exist_ok=True)
    (output/'abstraction/tables.md').write_text(render_markdown(data,definition))
    write_dimension_csv(output/'abstraction/dimensions.csv',data)
    figure,_=draw_abstraction(data);save_figure(figure,output/'abstraction/mechanism.png')
    config=data.get('analysis',{}).get('workspace_sweep',{})
    sweep=sweep_workspace(data,q_min=config.get('q_min_deg',0),q_max=config.get('q_max_deg',90),steps=config.get('steps',181))
    save_figure(draw_workspace_report(data,sweep),output/'workspace/mechanism.png')
    write_workspace_csv(output/'workspace/mechanism_samples.csv',data,sweep)
    if data.get('mass_model'):
        torque=analyze_torque(data,sweep)
        save_figure(draw_torque_report(data,torque),output/'torque/report.png')
        write_torque_csv(output/'torque/samples.csv',torque)
        write_yaml(output/'torque/summary.yaml',{'status':data['mass_model'].get('status','unspecified'),
                   'model':'mechanism gravity only','includes_hand_contact_loads':False,
                   'peak_absolute_input_torque_Nm':float(np.max(np.abs(torque.total_nm)))})
    else:analysis_status(output,'torque','not_evaluated','No mass/load model is defined; no torque values are inferred.')
    if data['mechanism']['id']=='mechanism_1' and not data.get('human_hand_model'):
        from mechanism_viewer import MechanismViewer
        viewer=MechanismViewer(data)
        viewer.export(output)
        plt.close(viewer.figure)
    return output


def discover_definitions(inputs):
    paths=[]
    for item in inputs:
        item=Path(item)
        if item.is_dir():
            paths.extend(p for p in sorted(item.rglob('mechanism.yaml'))
                         if not {'_archive','input'}.intersection(p.relative_to(item).parts[:-1]))
        elif item.is_file():paths.append(item)
        else:raise FileNotFoundError(f'input does not exist: {item}')
    return list(dict.fromkeys(p.resolve() for p in paths))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('inputs',type=Path,nargs='*')
    parser.add_argument('--output-dir',type=Path)
    parser.add_argument('--finger',action='append')
    parser.add_argument('--gif-frames',type=int,default=32)
    args=parser.parse_args()
    if len(args.inputs)==1 and (args.inputs[0]/'manifest.yaml').is_file():
        from version_analysis import run_version_analysis
        out=run_version_analysis(args.inputs[0],args.output_dir,tuple(args.finger) if args.finger else None,gif_frames=args.gif_frames)
        print(f'Overall analysis written to {out}')
        return

    try:paths=discover_definitions(args.inputs or [DEFAULT_ABSTRACTION])
    except FileNotFoundError as error:parser.error(str(error))
    if not paths:parser.error('no mechanism.yaml found')
    if args.output_dir and len(paths)!=1:parser.error('--output-dir requires exactly one mechanism.yaml')
    for path in paths:
        out=run_analysis(path,args.output_dir.resolve() if args.output_dir else None,tuple(args.finger) if args.finger else None)
        print(f'Analysis for {path} written to {out}')


if __name__=='__main__':main()
