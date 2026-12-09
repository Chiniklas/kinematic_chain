"""Manipulate selectable A–H mechanisms through their solved input coordinate."""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
from matplotlib.widgets import Button, Slider
import numpy as np
import yaml

from mechanism1 import NAMES, initial_positions, propagate, valid_sweep


def signed_sweep(document, minimum=-90., maximum=90., step=.25):
    positive_q,positive_points,report=valid_sweep(document,maximum,step)
    negative_q=np.linspace(0.,minimum,max(3,int(np.ceil(abs(minimum)/step))+1))
    negative_points,margin=propagate(initial_positions(document),negative_q)
    bad=np.flatnonzero(margin.reshape(2,-1).min(axis=0)<1e-8)
    stop=int(bad[0]) if len(bad) else len(negative_q)
    q=np.r_[negative_q[1:stop][::-1],positive_q]
    points=np.concatenate([negative_points[1:stop][::-1],positive_points])
    maximum_error=0.
    for row in document['dimensions']:
        a,b=(NAMES.index(n) for n in row['nodes'])
        maximum_error=max(maximum_error,float(abs(np.linalg.norm(points[:,a]-points[:,b],axis=-1)-row['value']).max()))
    if maximum_error>1e-7:raise ValueError('The signed sweep violates rigid-member lengths')
    report.update(minimum_input_deg=float(q[0]),maximum_dimension_error_mm=maximum_error,
                  fixed_AB_motion_mm=float(abs(points[:,:2]-points[0,:2]).max()))
    return q,points,report


def motion_for(document,minimum=None,maximum=None,step=.25):
    fixed={n['id'] for n in document['nodes'] if n['fixed']}
    if fixed=={'a','b'} and not document.get('finger_motion'):
        return signed_sweep(document,-90. if minimum is None else minimum,90. if maximum is None else maximum,step)
    settings=document.get('analysis',{}).get('workspace_sweep',{})
    maximum=float(maximum if maximum is not None else document.get('optimization_provenance',{}).get('terminal_input_deg',settings.get('q_max_deg',90.)))
    minimum=float(minimum if minimum is not None else 0.)
    steps=max(3,int(np.ceil((maximum-minimum)/step))+1)
    if document.get('finger_motion'):
        q=np.linspace(0.,maximum,steps);points,margin=propagate(initial_positions(document),q)
        if margin.min()<=0:raise ValueError('The selected finger-motion range cannot close')
    else:
        from workspace_sweep import sweep_workspace
        sweep=sweep_workspace(document,q_min=minimum,q_max=maximum,steps=steps)
        q=np.array([p.q_deg for p in sweep.poses]);points=np.array([[p.positions[n] for n in NAMES] for p in sweep.poses])
    error=0.;change=0.
    for row in document['dimensions']:
        a,b=(NAMES.index(n) for n in row['nodes'])
        length=np.linalg.norm(points[:,a]-points[:,b],axis=-1)
        error=max(error,float(abs(length-row['value']).max()))
        change=max(change,float(abs(length-length[0]).max()))
    indices=[NAMES.index(n) for n in fixed]
    tolerance=max(1e-7,float(settings.get('solver_tolerance_mm',1e-8))*10)
    if change>tolerance:raise ValueError('The selected motion changes a rigid-body distance')
    return q,points,{'maximum_dimension_error_mm':error,'maximum_rigid_length_change_mm':change,'minimum_input_deg':float(q[0]),'maximum_input_deg':float(q[-1]),
        'fixed_body_motion_mm':float(abs(points[:,indices]-points[0,indices]).max())}


def viewer_payload(document,q=None,points=None):
    if q is None:q,points,_=motion_for(document)
    fixed=[j for j,n in enumerate(document['nodes']) if n['fixed']]
    ground=next(b for b in document['bodies'] if b['kind']=='ground')
    ground_points=document.get('display',{}).get('ground_vertices_mm',[document['nodes'][NAMES.index(n)]['initial_position_mm'] for n in ground['nodes']])
    allpoints=np.r_[points.reshape(-1,2),np.asarray(ground_points)]
    fixed_name=''.join(n.upper() for n in ground['nodes'])
    driven=next(b for b in document['bodies'] if b['id']==document['actuators'][0]['body'])
    driven_name=''.join(n.upper() for n in driven['nodes'])
    title=document['mechanism']['name']
    finger=bool(document.get('finger_motion'))
    if fixed_name=='AB' and not finger:title='Mecha1 · original reference (counter-bending geometry)'
    angles=None
    if finger:
        from finger_analysis import flexion
        values=flexion(points);angles=np.where(abs(values)<1e-8,0.,values).tolist()
    return {'q':q.tolist(),'poses':points.tolist(),'ground':ground_points,'bodies':document['bodies'],
        'zero':int(np.argmin(abs(q))),'bounds':[(allpoints.min(axis=0)-13).tolist(),(allpoints.max(axis=0)+13).tolist()],
        'fixed':fixed,'fixed_name':fixed_name,'title':title,'caption':f'Fixed {fixed_name} · driven {driven_name}',
        'finger':finger,'angles':angles,
        'footer':'ADE / DCG / GFH are the finger bodies; AD / DG / GH are the anatomical spans.' if finger else 'Linkage-core motion. Original reference geometry may counter-bend; it is not a validated human-curl profile.' if fixed_name=='AB' else 'Linkage-core motion; this view does not display the separate human hand.'}


class MechanismViewer:
    def __init__(self,document,minimum=None,maximum=None,step=.25):
        self.document=document
        self.q,self.points,self.report=motion_for(document,minimum,maximum,step)
        self.metadata=viewer_payload(document,self.q,self.points)
        self.fixed_nodes=self.metadata['fixed']
        self.index=int(np.argmin(abs(self.q)));self.zero=self.index
        self.running=False;self.direction=1;self.dragging=None;self._syncing=False
        self.figure,self.axis=plt.subplots(figsize=(12,7))
        self.figure.subplots_adjust(left=.075,right=.97,bottom=.29,top=.83)
        self.figure.suptitle(self.metadata['title'],x=.075,ha='left',fontsize=20,fontweight='bold')
        self.figure.text(.075,.895,'Drag any moving joint, or use the motor slider. Space: play/pause · R: reset · arrows: step.',fontsize=10,color='#475569')
        ground=self.metadata['ground']
        all_points=np.r_[self.points.reshape(-1,2),np.asarray(ground)]
        lo=all_points.min(axis=0)-13;hi=all_points.max(axis=0)+13
        self.bounds=(lo,hi)
        self.axis.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),xlabel='x (mm)',ylabel='y (mm)')
        self.axis.set_aspect('equal');self.axis.grid(alpha=.15)
        self.axis.spines[['right','top']].set_visible(False)
        self.axis.plot(self.points[:,7,0],self.points[:,7,1],ls=':',color='#cbd5e1',lw=1,label='H path')
        self.artists=[]
        for body in document['bodies']:
            color=body['color'];nodes=[NAMES.index(n) for n in body['nodes']]
            if body['kind']=='ground':
                artist=Polygon(ground,closed=True,facecolor=color+'25',edgecolor=color,hatch='///',lw=2,zorder=2)
                self.axis.add_patch(artist)
            elif len(nodes)>=3:
                artist=Polygon(self.points[self.index,nodes],closed=True,facecolor=color+'25',edgecolor=color,lw=2,zorder=3)
                self.axis.add_patch(artist);self.artists.append((artist,nodes,True))
            else:
                artist,=self.axis.plot(*self.points[self.index,nodes].T,color=color,lw=3.5,zorder=4,solid_capstyle='round')
                self.artists.append((artist,nodes,False))
        self.joints=self.axis.scatter(self.points[self.index,:7,0],self.points[self.index,:7,1],s=43,
            c=['#0f172a' if j in self.fixed_nodes else 'white' for j in range(7)],edgecolors='#0f172a',zorder=6)
        self.tip,=self.axis.plot(*self.points[self.index,7],marker='D',ms=6,mfc='white',mec='#dc2626',zorder=7)
        offsets={'a':(-10,14),'b':(-4,-19),'c':(13,-18),'d':(-13,-18),'e':(0,15),'f':(6,-18),'g':(8,15),'h':(10,9)}
        self.labels=[self.axis.annotate(n.upper(),self.points[self.index,j],xytext=offsets[n],textcoords='offset points',
            fontsize=10,bbox=dict(fc='white',ec='none',alpha=.8,pad=.5),
            arrowprops=dict(arrowstyle='-',lw=.5,color='#94a3b8'),zorder=8) for j,n in enumerate(NAMES)]
        self.bone_artists=[]
        if self.metadata['finger']:
            self.figure.text(.075,.85,'ADE: proximal  |  DCG: middle  |  GFH: distal  ·  A/D/G are MCP/PIP/DIP',fontsize=10)
            for a,b,label,color in ((0,3,'ADE','#64748b'),(3,6,'DCG','#059669'),(6,7,'GFH','#dc2626')):
                line,=self.axis.plot([],[],color=color,lw=4,zorder=5)
                text=self.axis.text(0,0,label,fontsize=9,color=color,ha='center',bbox=dict(fc='white',ec='none',alpha=.8,pad=.5),zorder=8)
                self.bone_artists.append((line,text,a,b))
        self.status=self.figure.text(.075,.19,'',fontsize=11)
        self.slider=Slider(self.figure.add_axes([.16,.115,.70,.035]),'Motor q (°)',self.q[0],self.q[-1],valinit=0.,valstep=self.q)
        self.slider.on_changed(self._slider_changed)
        self.buttons=[]
        for label,x,callback in [('◀',.25,lambda event:self.step(-1)),('Play',.36,self.toggle),
                                 ('Reset',.49,self.reset),('▶',.62,lambda event:self.step(1))]:
            button=Button(self.figure.add_axes([x,.035,.10,.045]),label)
            button.on_clicked(callback);self.buttons.append(button)
        self.play_button=self.buttons[1]
        self.figure.canvas.mpl_connect('button_press_event',self._press)
        self.figure.canvas.mpl_connect('motion_notify_event',self._motion)
        self.figure.canvas.mpl_connect('button_release_event',self._release)
        self.figure.canvas.mpl_connect('key_press_event',self._key)
        self.timer=self.figure.canvas.new_timer(interval=40);self.timer.add_callback(self._tick)
        self.set_index(self.index)

    def set_index(self,index):
        self.index=int(np.clip(index,0,len(self.q)-1));p=self.points[self.index]
        for artist,nodes,polygon in self.artists:
            if polygon:artist.set_xy(p[nodes])
            else:artist.set_data(*p[nodes].T)
        self.joints.set_offsets(p[:7]);self.tip.set_data([p[7,0]],[p[7,1]])
        for j,label in enumerate(self.labels):label.xy=p[j]
        for line,text,a,b in self.bone_artists:
            segment=p[[a,b]];line.set_data(*segment.T)
            direction=segment[1]-segment[0];normal=np.array([-direction[1],direction[0]])/np.linalg.norm(direction)
            text.set_position(segment.mean(axis=0)+normal*6)
        joint_text=''
        if self.metadata['angles'] is not None:
            angles=self.metadata['angles'][self.index]
            joint_text=f' · MCP {angles[0]:.1f}° · PIP {angles[1]:.1f}° · DIP {angles[2]:.1f}°'
        self.status.set_text(f"q = {self.q[self.index]:.2f}° · fixed {self.metadata['fixed_name']}"+joint_text)
        self._syncing=True
        self.slider.set_val(float(self.q[self.index]))
        self._syncing=False
        self.figure.canvas.draw_idle()

    def _slider_changed(self,value):
        if self._syncing:return
        self.pause();self.set_index(int(np.argmin(abs(self.q-value))))

    def pause(self):
        self.running=False;self.timer.stop();self.play_button.label.set_text('Play')

    def toggle(self,event=None):
        if self.running:self.pause()
        else:self.running=True;self.timer.start();self.play_button.label.set_text('Pause')

    def step(self,direction):
        self.pause();self.set_index(self.index+direction)

    def reset(self,event=None):
        self.pause();self.set_index(self.zero)

    def _tick(self):
        if not self.running:return
        index=self.index+self.direction
        if index<0 or index>=len(self.q):self.direction*=-1;index=self.index+self.direction
        self.set_index(index)

    def drag_to(self,node,position):
        if NAMES.index(node) in self.fixed_nodes:return
        j=NAMES.index(node)
        index=np.argmin(np.sum((self.points[:,j]-np.asarray(position))**2,axis=1))
        self.pause();self.set_index(int(index))

    def _press(self,event):
        if event.inaxes!=self.axis or event.button!=1:return
        moving=[j for j in range(8) if j not in self.fixed_nodes]
        screen=self.axis.transData.transform(self.points[self.index,moving])
        distances=np.linalg.norm(screen-np.array([event.x,event.y]),axis=1)
        if distances.min()<15:self.dragging=NAMES[moving[int(distances.argmin())]];self.pause()

    def _motion(self,event):
        if self.dragging and event.inaxes==self.axis:self.drag_to(self.dragging,(event.xdata,event.ydata))

    def _release(self,event):self.dragging=None

    def _key(self,event):
        if event.key==' ':self.toggle()
        elif event.key=='r':self.reset()
        elif event.key=='left':self.step(-1)
        elif event.key=='right':self.step(1)

    def export(self,output,catalog=None):
        output=Path(output);output.mkdir(parents=True,exist_ok=True)
        self.reset();self.figure.savefig(output/'preview.png',dpi=150)
        self.export_html(output/'interactive.html',catalog)
        indices=np.linspace(self.zero,len(self.q)-1,45).round().astype(int)
        timeline=np.r_[indices,indices[-2:0:-1]]
        animation=FuncAnimation(self.figure,lambda i:self.set_index(timeline[i]),frames=len(timeline),interval=100,blit=False)
        animation.save(output/'motion.gif',writer=PillowWriter(fps=10),dpi=75)
        self.reset()
        (output/'checks.yaml').write_text(yaml.safe_dump(self.report,sort_keys=False))

    def export_html(self,path,catalog=None):
        payload=catalog or [self.metadata]
        page=HTML.replace('__PAYLOAD__',json.dumps(payload,separators=(',',':')))
        Path(path).parent.mkdir(parents=True,exist_ok=True);Path(path).write_text(page)


HTML='''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Interactive mechanisms</title><style>
*{box-sizing:border-box}body{margin:0;background:#f1f5f9;color:#0f172a;font:16px system-ui,sans-serif}
main{max-width:1100px;margin:24px auto;padding:24px;background:white;border-radius:16px;box-shadow:0 10px 40px #0f172a12}
h1{margin:0 0 8px;font-size:28px}p{color:#475569;margin:8px 0 16px}.controls{display:flex;align-items:center;gap:12px;flex-wrap:wrap}
canvas{display:block;width:100%;height:520px;touch-action:none;border:1px solid #e2e8f0;border-radius:10px;cursor:grab}
canvas:active{cursor:grabbing}button{border:1px solid #cbd5e1;background:#f8fafc;padding:10px 18px;border-radius:8px;cursor:pointer;font:inherit}
select{max-width:100%;font:inherit;padding:8px;border:1px solid #cbd5e1;border-radius:8px;background:white}button:hover{background:#e2e8f0}input[type=range]{flex:1;min-width:220px;accent-color:#2563eb}output{min-width:100px;font-variant-numeric:tabular-nums;font-weight:600}
.foot{font-size:13px;margin-top:16px}.legend{display:flex;gap:20px;flex-wrap:wrap;font-size:14px;margin:16px 0}.legend span::before{content:'●';color:var(--c);padding-right:7px}
@media(max-width:600px){main{margin:0;padding:16px}canvas{height:400px}h1{font-size:23px}}
</style><main><div class="controls"><label for="selector">Mechanism</label><select id="selector" aria-label="Mechanism selector"></select></div><h1 id="heading"></h1><p id="caption"></p><p>Drag a moving joint or H, or use the input slider. Both loops stay closed.</p>
<canvas id="mechanism" aria-label="Interactive A-H mechanism" tabindex="0"></canvas>
<div class="legend"><span style="--c:#64748b">ADE</span><span style="--c:#059669">DCG</span><span style="--c:#dc2626">GFH</span><span style="--c:#8b5cf6">BC · passive rod</span><span style="--c:#d97706">EF · passive rod</span></div>
<div class="controls"><button id="previous" aria-label="Previous angle">◀</button><button id="play">Play</button><button id="reset">Reset</button><button id="next" aria-label="Next angle">▶</button>
<input id="angle" type="range" aria-label="Motor angle slider" min="0" step="1"><output id="readout"></output></div>
<p id="status" class="foot"></p><p class="foot">Positive q is clockwise. Space: play/pause · R: reset · arrow keys: step. Motion stops before loop closure becomes impossible. <span id="profile-note"></span></p>
</main><script>
const catalog=__PAYLOAD__;let data=catalog[0];const canvas=document.getElementById('mechanism'),ctx=canvas.getContext('2d'),slider=document.getElementById('angle'),readout=document.getElementById('readout'),play=document.getElementById('play');
let index=data.zero,running=false,direction=1,dragging=null,last=0,scale=1,ox=0,oy=0,W=0,H=0;slider.max=data.q.length-1;
function screen(p){return [ox+p[0]*scale,oy-p[1]*scale]}function world(x,y){return [(x-ox)/scale,(oy-y)/scale]}
function path(points){ctx.beginPath();points.map(screen).forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p))}
function draw(){const rect=canvas.getBoundingClientRect(),dpr=devicePixelRatio||1;W=rect.width;H=rect.height;canvas.width=W*dpr;canvas.height=H*dpr;ctx.scale(dpr,dpr);ctx.clearRect(0,0,W,H);
const [lo,hi]=data.bounds;scale=Math.min((W-70)/(hi[0]-lo[0]),(H-60)/(hi[1]-lo[1]));ox=(W-(hi[0]+lo[0])*scale)/2;oy=(H+(hi[1]+lo[1])*scale)/2;
ctx.font='12px system-ui';ctx.lineWidth=1;ctx.strokeStyle='#e2e8f0';ctx.fillStyle='#64748b';
for(let x=Math.ceil(lo[0]/20)*20;x<hi[0];x+=20){path([[x,lo[1]],[x,hi[1]]]);ctx.stroke();const p=screen([x,lo[1]]);ctx.fillText(x,p[0]-8,p[1]+18)}
for(let y=Math.ceil(lo[1]/20)*20;y<hi[1];y+=20){path([[lo[0],y],[hi[0],y]]);ctx.stroke();const p=screen([lo[0],y]);ctx.fillText(y,p[0]-28,p[1]+4)}
ctx.strokeStyle='#cbd5e1';ctx.setLineDash([3,5]);path(data.poses.map(p=>p[7]));ctx.stroke();ctx.setLineDash([]);
const pose=data.poses[index];
for(const body of data.bodies){const pts=body.kind==='ground'?data.ground:body.nodes.map(n=>pose[n.charCodeAt(0)-97]);path(pts);ctx.strokeStyle=body.color;ctx.fillStyle=body.color+'25';ctx.lineWidth=body.nodes.length===2&&body.kind!=='ground'?4:2;
if(pts.length>2){ctx.closePath();ctx.fill();if(body.kind==='ground'){ctx.save();ctx.clip();ctx.strokeStyle=body.color+'88';ctx.lineWidth=1;for(let x=-H;x<W+H;x+=10){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x+H,H);ctx.stroke()}ctx.restore();path(pts);ctx.closePath();ctx.strokeStyle=body.color}}ctx.stroke()}
if(data.finger){for(const [a,b,label,color] of [[0,3,'ADE','#64748b'],[3,6,'DCG','#059669'],[6,7,'GFH','#dc2626']]){path([pose[a],pose[b]]);ctx.strokeStyle=color;ctx.lineWidth=5;ctx.stroke();const mid=[(pose[a][0]+pose[b][0])/2,(pose[a][1]+pose[b][1])/2],dx=pose[b][0]-pose[a][0],dy=pose[b][1]-pose[a][1],len=Math.hypot(dx,dy);const [x,y]=screen([mid[0]-dy/len*6,mid[1]+dx/len*6]);ctx.fillStyle='white';ctx.fillRect(x-16,y-12,32,17);ctx.fillStyle=color;ctx.font='bold 12px system-ui';ctx.fillText(label,x-13,y)}}
const offsets=[[-15,-14],[-7,24],[12,24],[-20,20],[-5,-15],[8,24],[8,-13],[12,-9]];
for(let j=0;j<8;j++){const [x,y]=screen(pose[j]);ctx.beginPath();ctx.arc(x,y,j===7?6:5,0,Math.PI*2);ctx.fillStyle=data.fixed.includes(j)?'#0f172a':'white';ctx.fill();ctx.strokeStyle=j===7?'#dc2626':'#0f172a';ctx.lineWidth=1.5;ctx.stroke();
ctx.font='bold 14px system-ui';const [dx,dy]=offsets[j];ctx.fillStyle='white';ctx.fillRect(x+dx-2,y+dy-13,17,18);ctx.fillStyle='#0f172a';ctx.fillText(String.fromCharCode(65+j),x+dx,y+dy)}
slider.value=index;readout.value=data.q[index].toFixed(2)+'°';canvas.dataset.frame=index;canvas.dataset.angle=data.q[index];
document.getElementById('status').textContent='Fixed '+data.fixed_name+' · range '+data.q[0].toFixed(2)+'° to '+data.q.at(-1).toFixed(2)+'°'+(data.angles?' · MCP '+data.angles[index][0].toFixed(1)+'° · PIP '+data.angles[index][1].toFixed(1)+'° · DIP '+data.angles[index][2].toFixed(1)+'°':'');}
function pause(){running=false;play.textContent='Play'}function set(i){index=Math.max(0,Math.min(data.q.length-1,Math.round(i)));draw()}
slider.addEventListener('input',()=>{pause();set(+slider.value)});play.onclick=()=>{running=!running;play.textContent=running?'Pause':'Play'};
document.getElementById('reset').onclick=()=>{pause();set(data.zero)};document.getElementById('previous').onclick=()=>{pause();set(index-1)};document.getElementById('next').onclick=()=>{pause();set(index+1)};
canvas.onpointerdown=e=>{const r=canvas.getBoundingClientRect(),target=[e.clientX-r.left,e.clientY-r.top],pose=data.poses[index];let distance=20;
for(let j=0;j<8;j++){if(data.fixed.includes(j))continue;const p=screen(pose[j]),d=Math.hypot(p[0]-target[0],p[1]-target[1]);if(d<distance){distance=d;dragging=j}}
if(dragging!==null){pause();canvas.setPointerCapture(e.pointerId)}};
canvas.onpointermove=e=>{if(dragging===null)return;const r=canvas.getBoundingClientRect(),target=world(e.clientX-r.left,e.clientY-r.top);let best=0,distance=Infinity;
data.poses.forEach((pose,i)=>{const p=pose[dragging],d=(p[0]-target[0])**2+(p[1]-target[1])**2;if(d<distance){distance=d;best=i}});set(best)};
canvas.onpointerup=()=>dragging=null;canvas.onpointercancel=()=>dragging=null;
document.onkeydown=e=>{if(e.code==='Space'){e.preventDefault();play.click()}else if(e.key.toLowerCase()==='r')document.getElementById('reset').click();else if(e.key==='ArrowLeft'){e.preventDefault();pause();set(index-1)}else if(e.key==='ArrowRight'){e.preventDefault();pause();set(index+1)}};
function tick(t){if(running&&t-last>40){if(index+direction<0||index+direction>=data.q.length)direction*=-1;set(index+direction);last=t}requestAnimationFrame(tick)}
const selector=document.getElementById('selector');catalog.forEach((item,i)=>{const option=document.createElement('option');option.value=i;option.textContent=item.title;selector.appendChild(option)});
function selectProfile(){pause();data=catalog[+selector.value];index=data.zero;slider.max=data.q.length-1;document.getElementById('heading').textContent=data.title;document.getElementById('caption').textContent=data.caption;document.getElementById('profile-note').textContent=data.footer;draw()}
selector.onchange=selectProfile;window.addEventListener('resize',draw);selectProfile();requestAnimationFrame(tick);
</script></html>'''
