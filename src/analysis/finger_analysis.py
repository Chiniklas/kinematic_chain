"""Overall joint-motion analysis for Mecha1's three anatomical finger segments."""
from pathlib import Path
import csv
import sys
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from matplotlib.animation import FuncAnimation,PillowWriter
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from candidate_io import write_yaml
from mechanism1 import initial_positions,propagate,NAMES


def flexion(points):
    bones=np.diff(points[:,[0,3,6,7]],axis=1)
    headings=np.rad2deg(np.unwrap(np.arctan2(bones[:,:,1],bones[:,:,0]),axis=0))
    return -np.c_[headings[:,0],np.diff(headings,axis=1)]


def draw_finger(axis,document,points,angles):
    for body in document['bodies']:
        poly=np.array([points[NAMES.index(n)] for n in body['nodes']]);color=body['color']
        if body['kind']=='ground':poly=np.array(document['display']['ground_vertices_mm'])
        if len(poly)>2:axis.add_patch(Polygon(poly,closed=True,facecolor=color+'18',edgecolor=color,lw=1.2,hatch='///' if body['kind']=='ground' else None,zorder=2))
        else:axis.plot(*poly.T,color=color,lw=1.8,zorder=3)
    for (a,b),label,color in zip(((0,3),(3,6),(6,7)),('ADE','DCG','GFH'),('#64748b','#059669','#dc2626')):
        segment=points[[a,b]];axis.plot(*segment.T,color=color,lw=4,zorder=4,solid_capstyle='round')
        direction=segment[1]-segment[0];normal=np.array([-direction[1],direction[0]])/np.linalg.norm(direction)
        axis.text(*segment.mean(axis=0)+normal*6,label,ha='center',va='center',fontsize=8,color=color,bbox=dict(fc='white',ec='none',alpha=.8,pad=.5),zorder=8)
    axis.scatter(points[:7,0],points[:7,1],s=13,c=['#0f172a']*2+['white']*5,edgecolors='#0f172a',lw=.8,zorder=6)
    for j in (0,1,3,6,7):axis.annotate(NAMES[j].upper(),points[j],xytext=(-5,-11),textcoords='offset points',fontsize=8)
    axis.set_aspect('equal');axis.grid(alpha=.12);axis.set(xlabel='x (mm)',ylabel='y (mm)')
    axis.set_title(f"{document['finger_motion']['finger'].title()} · A/D/G flexion {angles[0]:.1f}° / {angles[1]:.1f}° / {angles[2]:.1f}°",fontsize=10)


def _csv(path,rows):
    if not rows:return
    with path.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n');writer.writeheader();writer.writerows(rows)


def run_finger_analysis(documents,output,title='Mecha1 human-like finger motion',gif_frames=32):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    series=[];rows=[];summaries=[];lengths=[]
    for name,doc in documents:
        q=np.array(doc['optimization_provenance']['prescribed_input_schedule_deg'])
        points,margin=propagate(initial_positions(doc),q);angles=flexion(points);progress=q/q[-1]
        target=progress[:,None]*np.array(doc['finger_motion']['target_end_flexion_deg'])
        summary={'finger':name,'maximum_tracking_error_deg':float(abs(angles-target).max()),
                 'rms_tracking_error_deg':float(np.sqrt(np.mean((angles-target)**2))),
                 'minimum_joint_increment_deg':float(np.diff(angles,axis=0).min()),
                 'end_MCP_deg':float(angles[-1,0]),'end_PIP_deg':float(angles[-1,1]),'end_DIP_deg':float(angles[-1,2]),
                 'samples':len(q)}
        summaries.append(summary);series.append((doc,points,angles))
        lengths.extend({'finger':name,'dimension':d['id'],'length_mm':d['value']} for d in doc['dimensions'])
        for i in range(len(q)):
            row={'finger':name,'progress':float(progress[i]),'motor_deg':float(q[i])}
            row.update({joint+'_deg':float(angles[i,j]) for j,joint in enumerate(('MCP','PIP','DIP'))})
            row.update({joint+'_target_deg':float(target[i,j]) for j,joint in enumerate(('MCP','PIP','DIP'))})
            row.update({node.upper()+'_'+axis+'_mm':float(points[i,j,k]) for j,node in enumerate(NAMES) for k,axis in enumerate(('x','y'))})
            rows.append(row)
    if not series:
        for name in ('motion.gif','joint_flexion.png','assemblies.png','workspace.csv','summary.csv','summary.yaml','link_lengths.csv'):
            (output/name).unlink(missing_ok=True)
        write_yaml(output/'status.yaml',{'status':'rejected_motion','reason':'No accepted human-like finger motion is available.'});return output
    (output/'status.yaml').unlink(missing_ok=True)
    _csv(output/'summary.csv',summaries);_csv(output/'workspace.csv',rows);_csv(output/'link_lengths.csv',lengths)
    write_yaml(output/'summary.yaml',{'objective':'human_joint_flexion_tracking','fingers':summaries,
        'scope':'Sampled planar motion of AD/DG/GH; no external HR4 attachment or force model.'})
    cols=min(2,len(series));nrows=(len(series)+cols-1)//cols
    figure,axes=plt.subplots(nrows,cols,figsize=(6*cols,3.8*nrows),squeeze=False,layout='constrained')
    for axis,(doc,points,angles) in zip(axes.flat,series):
        progress=np.linspace(0,1,len(angles));target=progress[:,None]*np.array(doc['finger_motion']['target_end_flexion_deg'])
        for j,(label,color) in enumerate(zip(('MCP / A','PIP / D','DIP / G'),('#64748b','#059669','#dc2626'))):
            axis.plot(progress,angles[:,j],color=color,label=label,lw=2);axis.plot(progress,target[:,j],color=color,ls='--',lw=1)
        axis.set(title=doc['finger_motion']['finger'].title(),xlabel='Curl progress',ylabel='Downward flexion (degrees)');axis.grid(alpha=.15);axis.legend(frameon=False,fontsize=8)
    for axis in list(axes.flat)[len(series):]:axis.set_visible(False)
    figure.suptitle(title+' · solid: linkage · dashed: human reference',fontsize=13)
    figure.savefig(output/'joint_flexion.png',dpi=150);plt.close(figure)
    limits=[]
    for doc,points,angles in series:
        allpoints=np.r_[points.reshape(-1,2),np.array(doc['display']['ground_vertices_mm'])]
        limits.append((allpoints.min(axis=0)-13,allpoints.max(axis=0)+13))
    def figure_panels():
        fig,ax=plt.subplots(nrows,cols,figsize=(6*cols,4.6*nrows),squeeze=False,layout='constrained')
        for extra in list(ax.flat)[len(series):]:extra.set_visible(False)
        return fig,ax
    figure,axes=figure_panels()
    def draw(fraction):
        for axis,(doc,points,angles),(lo,hi) in zip(axes.flat,series,limits):
            axis.clear();i=round(fraction*(len(points)-1));draw_finger(axis,doc,points[i],angles[i])
            axis.set_xlim(lo[0],hi[0]);axis.set_ylim(lo[1],hi[1])
        figure.suptitle(title+f' · {fraction*100:.0f}% curl',fontsize=13)
    draw(1.);figure.savefig(output/'assemblies.png',dpi=150)
    timeline=np.r_[np.linspace(0,1,gif_frames),np.linspace(0,1,gif_frames)[-2:0:-1]]
    animation=FuncAnimation(figure,lambda i:draw(timeline[i]),frames=len(timeline),interval=125)
    animation.save(output/'motion.gif',writer=PillowWriter(fps=8),dpi=75);plt.close(figure)
    return output


def run_finger_version_analysis(version_dir,output=None,gif_frames=32,fingers=None):
    version=Path(version_dir);manifest=yaml.safe_load((version/'manifest.yaml').read_text())
    documents=[(name,yaml.safe_load((version/entry['definition']).read_text())) for name,entry in manifest['candidates'].items() if entry['accepted'] and (not fingers or name in fingers)]
    return run_finger_analysis(documents,output or version/'analysis',f"{manifest['version']} · Mecha1",gif_frames)
