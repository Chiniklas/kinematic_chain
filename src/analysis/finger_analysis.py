"""Overall Mecha1 motion analysis with separate mechanical and anatomical spans."""
from pathlib import Path
import csv
import sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle
from matplotlib.animation import FuncAnimation,PillowWriter
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from candidate_io import write_yaml
from mechanism1 import initial_positions,propagate,NAMES
from finger_interface import document_interface


def flexion(points):
    bones=np.diff(points[:,[0,3,6,7]],axis=1)
    headings=np.rad2deg(np.unwrap(np.arctan2(bones[:,:,1],bones[:,:,0]),axis=0))
    return -np.c_[headings[:,0],np.diff(headings,axis=1)]


def human_reference(document,progress):
    """Independent anatomical reference at MCP=[0,0], without mechanical offsets."""
    motion=document['finger_motion']
    lengths=np.array([motion['phalanx_lengths_mm'][n] for n in ('proximal','middle','distal')])
    angles=np.atleast_1d(progress)[:,None]*np.array(motion['target_end_flexion_deg'])
    headings=-np.deg2rad(np.cumsum(angles,axis=1))
    spans=lengths[None,:,None]*np.stack((np.cos(headings),np.sin(headings)),axis=-1)
    origin=np.broadcast_to(motion.get('human_MCP_position_mm',[0.,0.]),(len(angles),1,2))
    return np.concatenate((origin,origin+np.cumsum(spans,axis=1)),axis=1)


def draw_mount_reference(axis,document,points,angles):
    progress=float(angles[0])/document['finger_motion']['target_end_flexion_deg'][0]
    human=human_reference(document,[progress])[0]
    axis.plot(*human.T,'o--',color='#6b7280',lw=2,ms=3,zorder=1,label='Human reference')
    axis.plot([-25,0],[0,0],color='#9ca3af',lw=6,alpha=.5,zorder=1)
    axis.plot([0,points[0,0]],[0,points[0,1]],ls=':',color='#6b7280',lw=1,zorder=1)
    axis.annotate('human MCP',human[0],xytext=(-8,-14),textcoords='offset points',ha='right',fontsize=7,color='#6b7280')


def draw_finger(axis,document,points,angles,interface=None,frame=0):
    if interface:
        if interface.get('palm_polygon_mm'):axis.add_patch(Polygon(interface['palm_polygon_mm'],fc='#cbd5e1',ec='none',alpha=.6,zorder=.5))
        ca=np.asarray(interface['capsule_starts'][frame]);cb=np.asarray(interface['capsule_ends'][frame])
        for a,b,r in zip(ca,cb,interface['capsule_radii_mm']):
            delta=b-a;normal=np.array([-delta[1],delta[0]])/np.linalg.norm(delta)*r
            axis.add_patch(Polygon([a+normal,b+normal,b-normal,a-normal],fc='#cbd5e1',ec='none',alpha=.6,zorder=.5))
            for center in (a,b):axis.add_patch(Circle(center,r,fc='#cbd5e1',ec='none',alpha=.6,zorder=.5))
        if interface.get('kind')!='direct_pin':
            i=np.asarray(interface['I'][frame]);axis.plot(*np.array([points[7],i]).T,color='#7c3aed',lw=2,zorder=5)
            axis.scatter(*i,s=18,fc='white',ec='#7c3aed',zorder=7);axis.annotate('I',i,xytext=(5,6),textcoords='offset points',fontsize=8,color='#7c3aed')
        else:axis.scatter(*points[7],s=20,fc='white',ec='#7c3aed',zorder=7)
    elif document.get('mounting'):draw_mount_reference(axis,document,points,angles)
    for body in document['bodies']:
        poly=np.array([points[NAMES.index(n)] for n in body['nodes']]);color=body['color']
        if body['kind']=='ground':poly=np.array(document['display']['ground_vertices_mm'])
        if len(poly)>2:axis.add_patch(Polygon(poly,closed=True,facecolor=color+'30',edgecolor=color,lw=1.2,hatch='///' if body['kind']=='ground' else None,zorder=2))
        else:axis.plot(*poly.T,color=color,lw=1.8,zorder=3)
    for (a,b),label,color in zip(((0,3),(3,6),(6,7)),('ADE','DCG','GFH'),('#64748b','#059669','#dc2626')):
        segment=points[[a,b]];axis.plot(*segment.T,color=color,lw=4,zorder=4,solid_capstyle='round')
        direction=segment[1]-segment[0];normal=np.array([-direction[1],direction[0]])/np.linalg.norm(direction)
        axis.text(*segment.mean(axis=0)+normal*6,label,ha='center',va='center',fontsize=8,color=color,bbox=dict(fc='white',ec='none',alpha=.8,pad=.5),zorder=8)
    axis.scatter(points[:7,0],points[:7,1],s=13,c=['#0f172a']*2+['white']*5,edgecolors='#0f172a',lw=.8,zorder=6)
    for j in range(8):axis.annotate(NAMES[j].upper(),points[j],xytext=(-5,-11),textcoords='offset points',fontsize=8)
    axis.set_aspect('equal');axis.grid(alpha=.12);axis.set(xlabel='x (mm)',ylabel='y (mm)')
    axis.set_title(f"{document['finger_motion']['finger'].title()} · A/D/G flexion {angles[0]:.1f}° / {angles[1]:.1f}° / {angles[2]:.1f}°",fontsize=10)


def _csv(path,rows):
    if not rows:return
    with path.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n');writer.writeheader();writer.writerows(rows)


def run_finger_analysis(documents,output,title='Mecha1 human-like finger motion',gif_frames=32):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    series=[];rows=[];summaries=[];lengths=[];span_rows=[];mount_rows=[];interfaces={}
    for name,doc in documents:
        q=np.array(doc['optimization_provenance']['prescribed_input_schedule_deg'])
        points,margin=propagate(initial_positions(doc),q);angles=flexion(points);progress=q/q[-1]
        interface=document_interface(doc,q,points)
        if interface:progress=np.array(interface['progress']);interfaces[id(doc)]=interface
        direct=bool(interface and interface.get('kind')=='direct_pin')
        target=np.array(interface['hand_angles']) if direct else progress[:,None]*np.array(doc['finger_motion']['target_end_flexion_deg'])
        summary={'finger':name,'maximum_tracking_error_deg':float(abs(angles-target).max()),
                 'rms_tracking_error_deg':float(np.sqrt(np.mean((angles-target)**2))),
                 'minimum_joint_increment_deg':float(np.diff(angles,axis=0).min()),
                 'end_MCP_deg':float(angles[-1,0]),'end_PIP_deg':float(angles[-1,1]),'end_DIP_deg':float(angles[-1,2]),
                 'samples':len(q)}
        if interface:
            summary['maximum_mechanical_vs_hand_angle_difference_deg']=summary.pop('maximum_tracking_error_deg')
            summary['rms_mechanical_vs_hand_angle_difference_deg']=summary.pop('rms_tracking_error_deg')
            if direct:
                summary.update(maximum_H_pin_error_mm=float(max(interface['closure_error_mm'])),minimum_passive_hand_increment_deg=float(min(interface['minimum_joint_increment_deg'])),minimum_passive_hand_flexion_deg=float(min(interface['minimum_joint_flexion_deg'])),maximum_hand_limit_overshoot_deg=float(max(interface['joint_limit_overshoot_deg'])))
            if direct and interface.get('palm_clearance_mm') is not None:summary['minimum_palm_clearance_mm']=float(min(interface['palm_clearance_mm']))
            if not direct:summary.update(minimum_hand_clearance_mm=float(min(interface['clearance_mm'])),maximum_HI_closure_error_mm=float(max(interface['closure_error_mm'])),maximum_normal_deviation_deg=float(max(interface['normal_deviation_deg'])))
        if doc.get('mounting'):
            mount=doc['mounting'];a,b=points[0,:2]
            summary.update(AB_length_mm=float(np.linalg.norm(b-a)),A_hover_mm=float(a[1]),AB_tangential_component_mm=float(b[0]-a[0]))
            mount_rows.append({'finger':name,'A_x_mm':float(a[0]),'A_y_mm':float(a[1]),'B_x_mm':float(b[0]),'B_y_mm':float(b[1]),'AB_length_mm':float(np.linalg.norm(b-a))})
            for span,anatomical in zip(('AD','DG','GH'),('proximal','middle','distal')):
                human=float(doc['finger_motion']['phalanx_lengths_mm'][anatomical]);mechanical=float(doc['finger_motion']['mechanical_spans_mm'][span])
                span_rows.append({'finger':name,'span':span,'human_length_mm':human,'mechanical_length_mm':mechanical,'offset_mm':mechanical-human})
        summaries.append(summary);series.append((doc,points,angles))
        lengths.extend({'finger':name,'dimension':d['id'],'length_mm':d['value']} for d in doc['dimensions'])
        for i in range(len(q)):
            row={'finger':name,'progress':float(progress[i]),'input_q_deg' if interface else 'motor_deg':float(q[i])}
            if direct:
                if interface.get('palm_clearance_mm') is not None:row['palm_clearance_mm']=float(interface['palm_clearance_mm'][i])
                row.update(H_pin_error_mm=float(interface['closure_error_mm'][i]),hand_limit_overshoot_deg=float(interface['joint_limit_overshoot_deg'][i]))
                row.update({joint+'_'+axis+'_mm':float(interface['hand'][i][j][k]) for j,joint in enumerate(('Hand_MCP','Hand_PIP','Hand_DIP','Hand_tip')) for k,axis in enumerate(('x','y'))})
            elif interface:row.update(I_x_mm=float(interface['I'][i][0]),I_y_mm=float(interface['I'][i][1]),HI_length_mm=float(np.linalg.norm(points[i,7]-interface['I'][i])),HI_closure_error_mm=float(interface['closure_error_mm'][i]),normal_deviation_deg=float(interface['normal_deviation_deg'][i]),hand_clearance_mm=float(interface['clearance_mm'][i]))
            row.update({joint+'_deg':float(angles[i,j]) for j,joint in enumerate(('mechanism_A','mechanism_D','mechanism_G') if direct else ('MCP','PIP','DIP'))})
            row.update({joint+('_deg' if direct else '_target_deg'):float(target[i,j]) for j,joint in enumerate(('hand_MCP','hand_PIP','hand_DIP') if direct else ('MCP','PIP','DIP'))})
            row.update({node.upper()+'_'+axis+'_mm':float(points[i,j,k]) for j,node in enumerate(NAMES) for k,axis in enumerate(('x','y'))})
            rows.append(row)
    if not series:
        for name in ('motion.gif','joint_flexion.png','assemblies.png','workspace.csv','summary.csv','summary.yaml','link_lengths.csv','span_comparison.csv','mounting.csv','mounting.png','interface_checks.png'):
            (output/name).unlink(missing_ok=True)
        write_yaml(output/'status.yaml',{'status':'rejected_motion','reason':'No accepted human-like finger motion is available.'});return output
    (output/'status.yaml').unlink(missing_ok=True)
    _csv(output/'span_comparison.csv',span_rows);_csv(output/'mounting.csv',mount_rows)
    _csv(output/'summary.csv',summaries);_csv(output/'workspace.csv',rows);_csv(output/'link_lengths.csv',lengths)
    write_yaml(output/'summary.yaml',{'objective':documents[0][1]['finger_motion']['objective'],'fingers':summaries,
        'scope':'Direct H side pin with passive anatomical joint limits and monotonic flexion. Finger projection overlaps are permitted; configured palm clearances are checked. One passive hand freedom remains; unique equilibrium, lateral assembly spacing and input power are not evaluated.' if any(d.get('side_mount_attachment') for _,d in documents) else 'Fixed 10 mm dorsal HI, revolute H/I, full hand travel and finite-size sampled sagittal hand/link clearance. Mechanical angles are free; input power, layered hardware and full 3D packing are not evaluated.' if interfaces else 'Sampled planar mechanical joint motion. Dashed human reference is independent; hover and span offsets do not enforce anatomical joint coincidence, cuff mechanics or full hand clearance.'})
    cols=min(2,len(series));nrows=(len(series)+cols-1)//cols
    figure,axes=plt.subplots(nrows,cols,figsize=(6*cols,3.8*nrows),squeeze=False,layout='constrained')
    for axis,(doc,points,angles) in zip(axes.flat,series):
        progress=np.array(interfaces[id(doc)]['progress']) if id(doc) in interfaces else np.linspace(0,1,len(angles));target=np.array(interfaces[id(doc)]['hand_angles']) if doc.get('side_mount_attachment') else progress[:,None]*np.array(doc['finger_motion']['target_end_flexion_deg'])
        for j,(label,color) in enumerate(zip(('MCP / A','PIP / D','DIP / G'),('#64748b','#059669','#dc2626'))):
            axis.plot(progress,angles[:,j],color=color,label=label,lw=2);axis.plot(progress,target[:,j],color=color,ls='--',lw=1)
        axis.set(title=doc['finger_motion']['finger'].title(),xlabel='Curl progress',ylabel='Downward flexion (degrees)');axis.grid(alpha=.15);axis.legend(frameon=False,fontsize=8)
    for axis in list(axes.flat)[len(series):]:axis.set_visible(False)
    figure.suptitle(title+(' · mechanical articulation is free; dashed: hand reference' if interfaces else ' · solid: linkage · dashed: human reference'),fontsize=13)
    figure.savefig(output/'joint_flexion.png',dpi=150);plt.close(figure)
    if interfaces:
        side=any(d.get('side_mount_attachment') for _,d in documents)
        keys=('closure_error_mm','minimum_joint_flexion_deg','joint_limit_overshoot_deg','minimum_joint_increment_deg') if side else ('closure_error_mm','normal_deviation_deg','clearance_mm')
        labels=('H pin error (mm)','Minimum hand flexion (°)','Hand limit overshoot (°)','Minimum hand increment (°)') if side else ('HI closure error (mm)','HI normal deviation (°)','Hand clearance (mm)')
        if side and all(interfaces[id(d)].get('palm_clearance_mm') is not None for d,_,_ in series):
            keys+=('palm_clearance_mm',);labels+=('Palm clearance (mm)',)
        fig,ax=plt.subplots(len(keys),1,figsize=(10,3*len(keys)),layout='constrained')
        for doc,_,_ in series:
            detail=interfaces[id(doc)];progress=detail['progress'];label=doc['finger_motion']['finger']
            for axis,key in zip(ax,keys):
                values=detail[key];axis.plot(progress if len(values)==len(progress) else progress[1:],values,label=label)
        for axis,label in zip(ax,labels):axis.set(xlabel='Input travel progress' if side else 'Hand travel progress',ylabel=label);axis.grid(alpha=.15);axis.legend(frameon=False)
        if not side or keys[-1]=='palm_clearance_mm':ax[-1].axhline(.25,color='#dc2626',ls='--',label='Acceptance clearance')
        fig.suptitle(title+(' · passive hand anatomical constraints' if side else ' · fixed HI and interference checks'));fig.savefig(output/'interface_checks.png',dpi=150);plt.close(fig)
    limits=[]
    for doc,points,angles in series:
        allpoints=np.r_[points.reshape(-1,2),np.array(doc['display']['ground_vertices_mm'])]
        if doc.get('mounting') and id(doc) not in interfaces:allpoints=np.r_[allpoints,human_reference(doc,np.linspace(0,1,len(points))).reshape(-1,2),[[-25,0]]]
        if id(doc) in interfaces:
            detail=interfaces[id(doc)];ca=np.array(detail['capsule_starts']);cb=np.array(detail['capsule_ends']);r=np.array(detail['capsule_radii_mm'])
            allpoints=np.r_[allpoints,(ca-r[None,:,None]).reshape(-1,2),(ca+r[None,:,None]).reshape(-1,2),(cb-r[None,:,None]).reshape(-1,2),(cb+r[None,:,None]).reshape(-1,2)]
        limits.append((allpoints.min(axis=0)-13,allpoints.max(axis=0)+13))
    def figure_panels():
        fig,ax=plt.subplots(nrows,cols,figsize=(6*cols,4.6*nrows),squeeze=False,layout='constrained')
        for extra in list(ax.flat)[len(series):]:extra.set_visible(False)
        return fig,ax
    figure,axes=figure_panels()
    def draw(fraction):
        for axis,(doc,points,angles),(lo,hi) in zip(axes.flat,series,limits):
            axis.clear();i=round(fraction*(len(points)-1));draw_finger(axis,doc,points[i],angles[i],interfaces.get(id(doc)),i)
            axis.set_xlim(lo[0],hi[0]);axis.set_ylim(lo[1],hi[1])
        figure.suptitle(title+f' · {fraction*100:.0f}% curl',fontsize=13)
    if any(doc.get('mounting') for doc,_,_ in series):
        draw(0.)
        for axis,(doc,points,_) in zip(axes.flat,series):
            if doc.get('mounting'):
                axis.text(.03,.04,f"Shared AB = {doc['mounting']['AB_length_mm']:g} mm, normal to palm\nA hover = {doc['mounting']['A_hover_mm']:g} mm · dashed gray: human",transform=axis.transAxes,fontsize=8,bbox=dict(fc='white',ec='none',alpha=.9))
        figure.savefig(output/'mounting.png',dpi=150)
    draw(1.);figure.savefig(output/'assemblies.png',dpi=150)
    timeline=np.r_[np.linspace(0,1,gif_frames),np.linspace(0,1,gif_frames)[-2:0:-1]]
    animation=FuncAnimation(figure,lambda i:draw(timeline[i]),frames=len(timeline),interval=125)
    animation.save(output/'motion.gif',writer=PillowWriter(fps=8),dpi=75);plt.close(figure)
    return output


def run_finger_version_analysis(version_dir,output=None,gif_frames=32,fingers=None):
    version=Path(version_dir);manifest=yaml.safe_load((version/'manifest.yaml').read_text())
    documents=[(name,yaml.safe_load((version/entry['definition']).read_text())) for name,entry in manifest['candidates'].items() if entry['accepted'] and (not fingers or name in fingers)]
    return run_finger_analysis(documents,output or version/'analysis',f"{manifest['version']} · Mecha1",gif_frames)
