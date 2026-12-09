"""Manipulate the original fixed-AB Mecha1 through its single input coordinate."""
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


class Mechanism1Viewer:
    def __init__(self,document,minimum=-90.,maximum=90.,step=.25):
        self.document=document
        self.q,self.points,self.report=signed_sweep(document,minimum,maximum,step)
        self.index=int(np.argmin(abs(self.q)));self.zero=self.index
        self.running=False;self.direction=1;self.dragging=None;self._syncing=False
        self.figure,self.axis=plt.subplots(figsize=(12,7))
        self.figure.subplots_adjust(left=.075,right=.97,bottom=.29,top=.83)
        self.figure.suptitle('Mecha1 · fixed AB, driven ADE',x=.075,ha='left',fontsize=20,fontweight='bold')
        self.figure.text(.075,.895,'Drag any moving joint, or use the motor slider. Space: play/pause · R: reset · arrows: step.',fontsize=10,color='#475569')
        ground=document['display']['ground_vertices_mm']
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
            c=['#0f172a','#0f172a']+['white']*5,edgecolors='#0f172a',zorder=6)
        self.tip,=self.axis.plot(*self.points[self.index,7],marker='D',ms=6,mfc='white',mec='#dc2626',zorder=7)
        offsets={'a':(-10,14),'b':(-4,-19),'c':(13,-18),'d':(-13,-18),'e':(0,15),'f':(6,-18),'g':(8,15),'h':(10,9)}
        self.labels=[self.axis.annotate(n.upper(),self.points[self.index,j],xytext=offsets[n],textcoords='offset points',
            fontsize=10,bbox=dict(fc='white',ec='none',alpha=.8,pad=.5),
            arrowprops=dict(arrowstyle='-',lw=.5,color='#94a3b8'),zorder=8) for j,n in enumerate(NAMES)]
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
        self.status.set_text(f'q = {self.q[self.index]:.2f}°  ·  AB fixed  ·  valid connected range {self.q[0]:.2f}° to {self.q[-1]:.2f}° (positive clockwise)')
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
        if node in ('a','b'):return
        j=NAMES.index(node)
        index=np.argmin(np.sum((self.points[:,j]-np.asarray(position))**2,axis=1))
        self.pause();self.set_index(int(index))

    def _press(self,event):
        if event.inaxes!=self.axis or event.button!=1:return
        screen=self.axis.transData.transform(self.points[self.index,2:])
        distances=np.linalg.norm(screen-np.array([event.x,event.y]),axis=1)
        if distances.min()<15:self.dragging=NAMES[2+int(distances.argmin())];self.pause()

    def _motion(self,event):
        if self.dragging and event.inaxes==self.axis:self.drag_to(self.dragging,(event.xdata,event.ydata))

    def _release(self,event):self.dragging=None

    def _key(self,event):
        if event.key==' ':self.toggle()
        elif event.key=='r':self.reset()
        elif event.key=='left':self.step(-1)
        elif event.key=='right':self.step(1)

    def export(self,output):
        output=Path(output);output.mkdir(parents=True,exist_ok=True)
        self.reset();self.figure.savefig(output/'preview.png',dpi=150)
        self.export_html(output/'interactive.html')
        indices=np.linspace(0,len(self.q)-1,45).round().astype(int)
        timeline=np.r_[indices,indices[-2:0:-1]]
        animation=FuncAnimation(self.figure,lambda i:self.set_index(timeline[i]),frames=len(timeline),interval=100,blit=False)
        animation.save(output/'motion.gif',writer=PillowWriter(fps=10),dpi=75)
        self.reset()
        (output/'checks.yaml').write_text(yaml.safe_dump(self.report,sort_keys=False))

    def export_html(self,path):
        payload={'q':self.q.tolist(),'poses':self.points.tolist(),'ground':self.document['display']['ground_vertices_mm'],
                 'bodies':self.document['bodies'],'zero':self.zero,
                 'bounds':[self.bounds[0].tolist(),self.bounds[1].tolist()]}
        page=HTML.replace('__PAYLOAD__',json.dumps(payload,separators=(',',':')))
        Path(path).parent.mkdir(parents=True,exist_ok=True);Path(path).write_text(page)


HTML='''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Mecha1 interactive mechanism</title><style>
*{box-sizing:border-box}body{margin:0;background:#f1f5f9;color:#0f172a;font:16px system-ui,sans-serif}
main{max-width:1100px;margin:24px auto;padding:24px;background:white;border-radius:16px;box-shadow:0 10px 40px #0f172a12}
h1{margin:0 0 8px;font-size:28px}p{color:#475569;margin:8px 0 16px}.controls{display:flex;align-items:center;gap:12px;flex-wrap:wrap}
canvas{display:block;width:100%;height:520px;touch-action:none;border:1px solid #e2e8f0;border-radius:10px;cursor:grab}
canvas:active{cursor:grabbing}button{border:1px solid #cbd5e1;background:#f8fafc;padding:10px 18px;border-radius:8px;cursor:pointer;font:inherit}
button:hover{background:#e2e8f0}input[type=range]{flex:1;min-width:220px;accent-color:#2563eb}output{min-width:100px;font-variant-numeric:tabular-nums;font-weight:600}
.foot{font-size:13px;margin-top:16px}.legend{display:flex;gap:20px;flex-wrap:wrap;font-size:14px;margin:16px 0}.legend span::before{content:'●';color:var(--c);padding-right:7px}
@media(max-width:600px){main{margin:0;padding:16px}canvas{height:400px}h1{font-size:23px}}
</style><main><h1>Mecha1 · fixed AB, driven ADE</h1><p>Drag any moving joint or the red fingertip H. A and B stay fixed; both loops remain closed.</p>
<canvas id="mechanism" aria-label="Interactive Mecha1 linkage" tabindex="0"></canvas>
<div class="legend"><span style="--c:#2563eb">AB · fixed base</span><span style="--c:#64748b">ADE · input</span><span style="--c:#059669">CDG</span><span style="--c:#dc2626">FGH</span><span style="--c:#8b5cf6">BC</span><span style="--c:#d97706">EF</span></div>
<div class="controls"><button id="previous" aria-label="Previous angle">◀</button><button id="play">Play</button><button id="reset">Reset</button><button id="next" aria-label="Next angle">▶</button>
<input id="angle" type="range" aria-label="Motor angle slider" min="0" step="1"><output id="readout"></output></div>
<p id="status" class="foot"></p><p class="foot">Positive q is clockwise. Space: play/pause · R: reset · arrow keys: step. Motion stops before loop closure becomes impossible. This is the original nominal geometry, without an HR4 attachment.</p>
</main><script>
const data=__PAYLOAD__,canvas=document.getElementById('mechanism'),ctx=canvas.getContext('2d'),slider=document.getElementById('angle'),readout=document.getElementById('readout'),play=document.getElementById('play');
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
const offsets=[[-15,-14],[-7,24],[12,24],[-20,20],[-5,-15],[8,24],[8,-13],[12,-9]];
for(let j=0;j<8;j++){const [x,y]=screen(pose[j]);ctx.beginPath();ctx.arc(x,y,j===7?6:5,0,Math.PI*2);ctx.fillStyle=j<2?'#0f172a':'white';ctx.fill();ctx.strokeStyle=j===7?'#dc2626':'#0f172a';ctx.lineWidth=1.5;ctx.stroke();
ctx.font='bold 14px system-ui';const [dx,dy]=offsets[j];ctx.fillStyle='white';ctx.fillRect(x+dx-2,y+dy-13,17,18);ctx.fillStyle='#0f172a';ctx.fillText(String.fromCharCode(65+j),x+dx,y+dy)}
slider.value=index;readout.value=data.q[index].toFixed(2)+'°';canvas.dataset.frame=index;canvas.dataset.angle=data.q[index];
document.getElementById('status').textContent='AB fixed · connected motion range '+data.q[0].toFixed(2)+'° to '+data.q.at(-1).toFixed(2)+'° · coordinates in mm';}
function pause(){running=false;play.textContent='Play'}function set(i){index=Math.max(0,Math.min(data.q.length-1,Math.round(i)));draw()}
slider.addEventListener('input',()=>{pause();set(+slider.value)});play.onclick=()=>{running=!running;play.textContent=running?'Pause':'Play'};
document.getElementById('reset').onclick=()=>{pause();set(data.zero)};document.getElementById('previous').onclick=()=>{pause();set(index-1)};document.getElementById('next').onclick=()=>{pause();set(index+1)};
canvas.onpointerdown=e=>{const r=canvas.getBoundingClientRect(),target=[e.clientX-r.left,e.clientY-r.top],pose=data.poses[index];let distance=20;
for(let j=2;j<8;j++){const p=screen(pose[j]),d=Math.hypot(p[0]-target[0],p[1]-target[1]);if(d<distance){distance=d;dragging=j}}
if(dragging!==null){pause();canvas.setPointerCapture(e.pointerId)}};
canvas.onpointermove=e=>{if(dragging===null)return;const r=canvas.getBoundingClientRect(),target=world(e.clientX-r.left,e.clientY-r.top);let best=0,distance=Infinity;
data.poses.forEach((pose,i)=>{const p=pose[dragging],d=(p[0]-target[0])**2+(p[1]-target[1])**2;if(d<distance){distance=d;best=i}});set(best)};
canvas.onpointerup=()=>dragging=null;canvas.onpointercancel=()=>dragging=null;
document.onkeydown=e=>{if(e.code==='Space'){e.preventDefault();play.click()}else if(e.key.toLowerCase()==='r')document.getElementById('reset').click();else if(e.key==='ArrowLeft'){e.preventDefault();pause();set(index-1)}else if(e.key==='ArrowRight'){e.preventDefault();pause();set(index+1)}};
function tick(t){if(running&&t-last>40){if(index+direction<0||index+direction>=data.q.length)direction*=-1;set(index+direction);last=t}requestAnimationFrame(tick)}
window.addEventListener('resize',draw);draw();requestAnimationFrame(tick);
</script></html>'''
