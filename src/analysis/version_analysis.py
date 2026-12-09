"""One combined analysis and default motion GIF for a retained design version."""
from __future__ import annotations

import csv
import shutil
from pathlib import Path
from types import SimpleNamespace

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
import yaml

import collision_geometry as collision
from candidate_io import write_yaml
from combined_analysis import (
    analyze_combined, _draw_combined_pose, _draw_rounded_segment,
    _mechanism_frame, _perpendicular_deviation_deg,
)
from mechanism_schema import load_abstraction

FINGERS = ('index', 'middle', 'ring', 'little')
COLORS = {'index':'#2464a4','middle':'#187951','ring':'#a86916','little':'#8c4c9f'}


def _write_csv(path, rows):
    if not rows:
        path.unlink(missing_ok=True)
        return
    with path.open('w', newline='') as stream:
        writer=csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader(); writer.writerows(rows)


def _triangle_output(document):
    # Rendering metadata only: retain all points, lengths and motion records.
    for body in document['bodies']:
        if set(body['nodes']) == {'f','g','h'}:
            for key in ('render_shape','render_corner_node','render_arm_nodes','render_flesh_scale'):
                body.pop(key, None)


def _sample_rows(name, document, combined):
    target=next(t for t in document['finger_analysis_targets'] if t['objective']['finger']==name)
    objective=SimpleNamespace(data=target)
    problem=SimpleNamespace(nominal_design=document, dorsal_clearance_mm=combined.dorsal_clearance_mm)
    transform=_mechanism_frame(combined.mechanism_sweep.poses[0].positions,combined.ad_tilt_deg,combined.mechanism_data)
    samples=combined.fingers[0].samples
    q=np.array([s.q_deg for s in samples]);progress=np.array([s.progress for s in samples])
    h=np.array([s.h for s in samples]);r4=np.array([s.contact for s in samples])
    distal=np.array([s.distal_end for s in samples])-np.array([s.distal_start for s in samples])
    tangent=distal/np.linalg.norm(distal,axis=1)[:,None]
    normal=np.stack([-tangent[:,1],tangent[:,0]],axis=-1)
    vector=h-r4;unit=vector/np.linalg.norm(vector,axis=1)[:,None]
    normal_fraction=abs(np.sum(unit*normal,axis=1));tangent_fraction=abs(np.sum(unit*tangent,axis=1))
    attachment=next(a for a in document['exoskeleton_attachments'] if a['id']=='distal_output_rod')
    # Pending hardware joints never produce an invented force prediction.
    can_predict=(attachment.get('mechanism_interface')=='revolute' and attachment.get('hand_interface')=='revolute')
    dh=np.gradient(h/1000,np.deg2rad(q),axis=0,edge_order=2)
    arm=abs(np.sum(unit*dh,axis=1))
    cap=document.get('optimization_provenance',{}).get('curl_limit',1.)
    rows=[]
    for i,(sample,pose) in enumerate(zip(samples,combined.mechanism_sweep.poses)):
        positions={key:transform(point) for key,point in pose.positions.items()}
        capsules=collision._hand_capsules(problem,objective,float(progress[i]));clearances=[]
        for _,a,b in collision._mechanism_segments(problem,positions,12):
            clearances.extend(collision._segment_distance(a,b,c,d)-2-radius for _,c,d,radius in capsules)
        for _,polygon in collision._mechanism_polygons(problem,positions,12):
            clearances.extend(collision._segment_polygon_signed_distance(c,d,polygon,7)-2-radius for _,c,d,radius in capsules)
        rod=collision._trim_segment_endpoint(positions['h'],sample.contact,4,False)
        if rod:
            clearances.extend(collision._segment_distance(*rod,c,d)-1.5-radius for _,c,d,radius in capsules)
        gain=1/max(arm[i],1e-12) if can_predict else None
        rows.append({'finger':name,'motor_deg':float(q[i]),'motion_progress':float(progress[i]),
          'curl_command':float(progress[i]*cap),'H_x_mm':float(h[i,0]),'H_y_mm':float(h[i,1]),
          'R4_x_mm':float(r4[i,0]),'R4_y_mm':float(r4[i,1]),'rod_length_mm':float(attachment['assumed_length_mm']),
          'rod_error_mm':float(sample.rod_error_mm),'normal_error_deg':float(_perpendicular_deviation_deg(sample)),
          'clearance_mm':float(min(clearances)),'effective_arm_mm':float(arm[i]*1000),
          'rod_N_per_Nm':gain,'normal_N_per_Nm':None if gain is None else float(gain*normal_fraction[i]),
          'tangent_N_per_Nm':None if gain is None else float(gain*tangent_fraction[i]),
          'force_model':'ideal_pin_ended_rod' if can_predict else 'unavailable_pending_joint_definition'})
        for node,point in positions.items():
            rows[-1][node.upper()+'_x_mm']=float(point[0])
            rows[-1][node.upper()+'_y_mm']=float(point[1])
        joints,_=collision._hand_joint_geometry(problem,objective,float(progress[i]))
        for joint,point in zip(('MCP','PIP','DIP','Tip'),joints):
            rows[-1][joint+'_x_mm']=float(point[0])
            rows[-1][joint+'_y_mm']=float(point[1])
        rows[-1]['mechanism_loop_residual_mm']=float(pose.max_residual_mm)
    return rows


def _bounds(combined):
    transform=_mechanism_frame(combined.mechanism_sweep.poses[0].positions,combined.ad_tilt_deg,combined.mechanism_data)
    points=[transform(p) for pose in combined.mechanism_sweep.poses for p in pose.positions.values()]
    points.extend([(-90,-combined.dorsal_clearance_mm-25),(0,-combined.dorsal_clearance_mm)])
    for sample in combined.fingers[0].samples:
        points.extend((sample.distal_start,sample.distal_end,sample.contact))
    points=np.array(points);lo=points.min(axis=0)-10;hi=points.max(axis=0)+10
    return lo,hi


def _draw_panel(axis, name, combined, index, limits, show_initial=False):
    axis.clear();finger=combined.fingers[0]
    _draw_rounded_segment(axis,(-90,-combined.dorsal_clearance_mm),(0,-combined.dorsal_clearance_mm),25,'#737d89',.45,1,1)
    if show_initial:
        _draw_combined_pose(axis,combined,finger,0,.18,1.)
    _draw_combined_pose(axis,combined,finger,index,1.,1.6)
    sample=finger.samples[index];cap=combined.mechanism_data.get('optimization_provenance',{}).get('curl_limit',1.)
    axis.set(title=f'{name.title()} · curl {sample.progress*cap:.3f} · motor {sample.q_deg:.1f}°',xlabel='x (mm)',ylabel='y (mm)')
    lo,hi=limits;axis.set_xlim(lo[0],hi[0]);axis.set_ylim(lo[1],hi[1]);axis.set_aspect('equal');axis.grid(alpha=.12)


def run_version_analysis(version_dir, output=None, fingers=None, gif_frames=32, gif_fps=8):
    """Analyze all selected fingers together; a four-panel GIF is enabled by default."""
    version_dir=Path(version_dir).resolve();output=Path(output).resolve() if output else version_dir/'analysis'
    manifest=yaml.safe_load((version_dir/'manifest.yaml').read_text())
    if manifest.get('objective') in ('human_joint_flexion_tracking','minimize_maximum_HI_tangent_component','minimize_side_mount_size'):
        from finger_analysis import run_finger_version_analysis
        return run_finger_version_analysis(version_dir,output,gif_frames,fingers)
    selected=list(fingers) if fingers else [n for n in FINGERS if n in manifest['candidates']]
    if gif_frames<2 or gif_fps<1:
        raise ValueError('GIF needs at least two frames and positive fps')
    output.mkdir(parents=True,exist_ok=True)
    collections={};summaries=[];workspace=[];lengths=[]
    for name in selected:
        entry=manifest['candidates'][name]
        if entry.get('accepted') is False:
            summaries.append({'finger':name,'status':'rejected','reason':'No accepted motion is available'})
            continue
        definition=version_dir/entry['definition'];document=load_abstraction(definition);_triangle_output(document)
        combined=analyze_combined(document,fingers=(name,))
        rows=_sample_rows(name,document,combined);workspace.extend(rows)
        collections[name]=(combined,rows)
        cap=document.get('optimization_provenance',{}).get('curl_limit',1.)
        summaries.append({'finger':name,'status':'accepted_sampled_planar','curl_limit':float(cap),'fixed_HR4_mm':float(combined.rod_length_mm),
          'motor_end_deg':rows[-1]['motor_deg'],'max_normal_error_deg':max(r['normal_error_deg'] for r in rows),
          'minimum_clearance_mm':min(r['clearance_mm'] for r in rows),'max_rod_error_mm':max(r['rod_error_mm'] for r in rows),
          'validation_poses':len(rows)})
        lengths.extend({'finger':name,'dimension':d['id'],'length_mm':float(d['value'])} for d in document['dimensions'])
        lengths.append({'finger':name,'dimension':'L_tip_rod','length_mm':float(combined.rod_length_mm)})
    write_yaml(output/'summary.yaml',{'version':manifest['version'],'design':manifest.get('design'),'fingers':summaries,
      'scope':'Sampled planar hand–mechanism geometry; normalized ideal pin-ended force gain where hardware joints are specified.',
      'gif':{'path':'motion.gif','default':True,'forward_frames':gif_frames,'fps':gif_fps}})
    accepted=[r for r in summaries if r['status']=='accepted_sampled_planar']
    if not accepted:
        write_yaml(output/'status.yaml',{'status':'rejected_motion','reason':'No accepted finger motion; plots and GIF cannot be generated.'})
        for name in ('overview.png','assemblies.png','motion.gif','workspace.csv','force_transmission.csv','force_transmission.png','link_lengths.csv','summary.csv'):
            (output/name).unlink(missing_ok=True)
        return output
    (output/'status.yaml').unlink(missing_ok=True)
    _write_csv(output/'summary.csv',accepted);_write_csv(output/'workspace.csv',workspace);_write_csv(output/'link_lengths.csv',lengths)
    force_fields=('finger','motor_deg','motion_progress','curl_command','normal_error_deg','effective_arm_mm','rod_N_per_Nm','normal_N_per_Nm','tangent_N_per_Nm','force_model')
    _write_csv(output/'force_transmission.csv',[{key:r[key] for key in force_fields} for r in workspace if r['normal_N_per_Nm'] is not None])
    names=list(collections)
    with plt.rc_context({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False}):
        figure,axes=plt.subplots(1,2,figsize=(11.5,4.6),layout='constrained')
        for name,(combined,rows) in collections.items():
            x=[r['motion_progress'] for r in rows];color=COLORS[name];cap=combined.mechanism_data.get('optimization_provenance',{}).get('curl_limit',1.)
            axes[0].plot(x,[r['normal_error_deg'] for r in rows],label=f'{name.title()} · curl ≤ {cap:g}',color=color,lw=2)
            axes[1].plot(x,[r['clearance_mm'] for r in rows],color=color,lw=2)
        axes[0].set(title='Rod deviation from distal normal',xlabel='Motion progress (straight → permitted curl)',ylabel='Angle error (degrees)')
        axes[1].set(title='Sampled hand–mechanism clearance',xlabel='Motion progress (straight → permitted curl)',ylabel='Minimum signed clearance (mm)')
        axes[1].axhline(0,color='#687382',ls='--',lw=1)
        for axis in axes:axis.grid(alpha=.18)
        figure.legend(*axes[0].get_legend_handles_labels(),frameon=False,loc='lower center',bbox_to_anchor=(.5,-.075),ncol=4,fontsize=9)
        figure.suptitle(f"{manifest['version']} · overall finger analysis",fontsize=15)
        figure.savefig(output/'overview.png',dpi=180,bbox_inches='tight');plt.close(figure)
        figure,axis=plt.subplots(figsize=(9,4.5),layout='constrained')
        for name,(_,rows) in collections.items():
            if rows[0]['normal_N_per_Nm'] is None:continue
            x=[r['motion_progress'] for r in rows];axis.plot(x,[r['normal_N_per_Nm'] for r in rows],color=COLORS[name],label=name.title())
            axis.plot(x,[r['tangent_N_per_Nm'] for r in rows],color=COLORS[name],ls='--',lw=1)
        axis.set(title='Ideal cuff force gain · solid: normal · dashed: tangential',xlabel='Motion progress',ylabel='Force / motor torque (N/N·m)');axis.grid(alpha=.18)
        if axis.lines:axis.legend(frameon=False)
        else:axis.text(.5,.5,'Force model unavailable: hardware joints are unspecified',ha='center',va='center',transform=axis.transAxes)
        figure.savefig(output/'force_transmission.png',dpi=160);plt.close(figure)
        columns=2 if len(names)>1 else 1;row_count=(len(names)+columns-1)//columns
        figure,axes=plt.subplots(row_count,columns,figsize=(6*columns,4.2*row_count),squeeze=False,layout='constrained')
        limits={name:_bounds(collections[name][0]) for name in names}
        for axis,name in zip(axes.flat,names):
            combined=collections[name][0];_draw_panel(axis,name,combined,len(combined.fingers[0].samples)-1,limits[name],True)
        for axis in list(axes.flat)[len(names):]:axis.set_visible(False)
        figure.suptitle(f"{manifest['version']} · shaded FGH output bodies · faint: straight start",fontsize=14)
        figure.savefig(output/'assemblies.png',dpi=160);plt.close(figure)
        figure,axes=plt.subplots(row_count,columns,figsize=(6*columns,4.2*row_count),squeeze=False,layout='constrained')
        indices=np.linspace(0,1,gif_frames);timeline=np.r_[indices,indices[-2:0:-1]]
        for axis in list(axes.flat)[len(names):]:axis.set_visible(False)
        def draw(frame):
            fraction=timeline[frame]
            for axis,name in zip(axes.flat,names):
                combined=collections[name][0];index=round(fraction*(len(combined.fingers[0].samples)-1))
                _draw_panel(axis,name,combined,index,limits[name])
            figure.suptitle(f"{manifest['version']} · all-finger motion · {fraction*100:.0f}% of permitted curl",fontsize=14)
        animation=FuncAnimation(figure,draw,frames=len(timeline),interval=1000/gif_fps,blit=False)
        animation.save(output/'motion.gif',writer=PillowWriter(fps=gif_fps),dpi=75);plt.close(figure)
    # Only versions explicitly migrated to the overall layout lose superseded views.
    if manifest.get('analysis')=='analysis':
        for name in manifest['candidates']:
            old=version_dir/name/'analysis'
            if old.is_dir() and old.resolve()!=output:
                shutil.rmtree(old)
        (version_dir/'summary.csv').unlink(missing_ok=True)
    return output
