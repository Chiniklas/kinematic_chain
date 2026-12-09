"""Mecha1 synthesis for coordinated human-like flexion, without an HR4 interface."""
from __future__ import annotations

import copy
from datetime import datetime, timezone
from pathlib import Path
import json
import sys

import numpy as np
from scipy.optimize import least_squares, minimize
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'src/analysis')]
from candidate_io import write_outputs,write_yaml,file_record
from mechanism1 import propagate,initial_positions,DIMENSION_PAIRS,NAMES


def joint_flexion(points):
    bones=np.diff(points[:,[0,3,6,7]],axis=1)
    heading=np.rad2deg(np.unwrap(np.arctan2(bones[:,:,1],bones[:,:,0]),axis=0))
    return -np.c_[heading[:,0],np.diff(heading,axis=1)]


def _point_segment(p,a,b):
    v=b-a;fraction=np.clip(np.sum((p-a)*v,axis=-1)/np.maximum(np.sum(v*v,axis=-1),1e-15),0,1)
    return np.linalg.norm(p-a-fraction[:,None]*v,axis=-1)


def bone_clearance(points):
    a,b,c,d=(points[:,i] for i in (0,3,6,7))
    def cross(u,v):return u[:,0]*v[:,1]-u[:,1]*v[:,0]
    overlap=np.all(np.maximum(np.minimum(a,b),np.minimum(c,d))<=np.minimum(np.maximum(a,b),np.maximum(c,d))+1e-12,axis=1)
    intersects=overlap&(cross(b-a,c-a)*cross(b-a,d-a)<=0)&(cross(d-c,a-c)*cross(d-c,b-c)<=0)
    distance=np.minimum.reduce([_point_segment(a,c,d),_point_segment(b,c,d),_point_segment(c,a,b),_point_segment(d,a,b)])
    return np.where(intersects,0.,distance)


def validate_finger_configuration(config):
    if config.get('schema_version')!=1 or config.get('design')!='mechanism1':raise ValueError('Invalid Mecha1 configuration')
    if config.get('objective',{}).get('primary')!='human_joint_flexion_tracking':raise ValueError('Mecha1 requires human joint-flexion tracking')
    if config.get('fixed_parameters',{}).get('serial_spans') not in ('anatomical_phalanx_lengths','anatomical_lengths_with_offsets'):raise ValueError('Invalid mechanical span model')
    if set(config['curl_limits'])!={'index','middle','ring','little'} or any(not 0<float(v)<=1 for v in config['curl_limits'].values()):raise ValueError('Invalid finger curl caps')
    geometry=config['design_geometry']
    if not 0<geometry['AB_length_mm'][0]<geometry['AB_length_mm'][1]:raise ValueError('Invalid AB design bounds')
    if geometry['minimum_triangle_altitude_mm']<=0 or not 0<geometry['minimum_triangle_angle_deg']<60:raise ValueError('Invalid triangle shape limits')
    if config.get('mounting'):
        mount=config['mounting']
        if mount.get('mode')!='shared_palm_normal' or mount['AB_length_mm']<=0 or mount['A_hover_mm']<=0:raise ValueError('Invalid shared mounting')
        if mount.get('B_direction')!='dorsal':raise ValueError('Shared AB must point along the dorsal palm normal')
    if config['fixed_parameters']['serial_spans']=='anatomical_lengths_with_offsets':
        if not config.get('mounting'):raise ValueError('Offset spans require an explicit mounting reference')
        low,high=geometry['span_offset_bounds_mm']
        if not low<high or low<=-23:raise ValueError('Invalid span-offset bounds')
    s=config['solver']
    if s['collocation_samples']<3 or s['validation_samples']<s['collocation_samples'] or s['starts']<1:raise ValueError('Invalid sample/start settings')
    if config['acceptance']['maximum_tracking_error_deg']<=0:raise ValueError('Tracking tolerance must be positive')


class HumanFingerOptimizer:
    def __init__(self,finger,config):
        self.finger=finger;self.config=config
        self.source=yaml.safe_load((ROOT/config['definition']).read_text())
        self.anatomy=yaml.safe_load((ROOT/config['hand_definition']).read_text())
        reference=self.anatomy['fingers'][finger]
        self.lengths=np.array([reference['phalanx_lengths_mm'][n] for n in ('proximal','middle','distal')],float)
        self.cap=float(config['curl_limits'][finger])
        self.maxima=np.array([reference['joint_flexion_max_deg'][n] for n in ('mcp','pip','dip')],float)*self.cap
        self.mount=config.get('mounting')
        self.offset_spans=config['fixed_parameters']['serial_spans']=='anatomical_lengths_with_offsets'
        self.origin=np.array([0.,float(self.mount['A_hover_mm'])]) if self.mount else np.zeros(2)
        self.base=np.array([0.,float(self.mount['AB_length_mm'])]) if self.mount else initial_positions(self.source)['b']-initial_positions(self.source)['a']
        self.s=np.linspace(0,1,config['solver']['collocation_samples'])
        self.q=self.s*self.maxima[0]
        size=float(self.lengths[0]);distal=float(self.lengths[2])
        self.lower=np.array([-2*size,-2*size,-size,-2*size,-2*distal,-2*distal])
        self.upper=np.array([2*size,2*size,2.5*size,2*size,2*distal,2*distal])
        self.coordinate_order=['C_local_x','C_local_y','E_local_x','E_local_y','F_local_x','F_local_y']
        if not self.mount:
            bound=config['design_geometry']['AB_length_mm'][1]
            self.lower=np.r_[[-bound,-bound],self.lower];self.upper=np.r_[[bound,bound],self.upper]
            self.coordinate_order=['B_x','B_y']+self.coordinate_order
        if self.offset_spans:
            low,high=config['design_geometry']['span_offset_bounds_mm']
            self.lower=np.r_[self.lower,[low]*3];self.upper=np.r_[self.upper,[high]*3]
            self.coordinate_order+=['AD_offset','DG_offset','GH_offset']
        self.history=[]
        self.seed=self.initial_guess()

    def initial_guess(self,base=None,side=1):
        base=self.base if self.mount or base is None else np.asarray(base,float)
        # Linear constant-BC closure fit to the desired middle-segment headings.
        theta=-np.deg2rad(self.q)
        theta2=-np.deg2rad(self.s*(self.maxima[0]+self.maxima[1]))
        d=np.c_[np.cos(theta),np.sin(theta)]*self.lengths[0]
        zero=np.array([self.lengths[0],0.])-base
        rows=np.c_[np.sum((d-base)*np.c_[np.cos(theta2),np.sin(theta2)],axis=1),
                   np.sum((d-base)*np.c_[-np.sin(theta2),np.cos(theta2)],axis=1)]
        c=np.linalg.lstsq(2*(rows-zero),np.sum(zero*zero)-np.sum((d-base)**2,axis=1),rcond=None)[0]
        guess=np.r_[c,[.6*self.lengths[0],side*10.],[.4*self.lengths[2],-side*10.]]
        if not self.mount:guess=np.r_[base,guess]
        if self.offset_spans:guess=np.r_[guess,np.zeros(3)]
        return np.clip(guess,self.lower+.01,self.upper-.01)

    def geometry(self,x):
        x=np.asarray(x,float)
        if x.shape!=self.lower.shape:raise ValueError('Wrong number of design coordinates')
        base=self.base if self.mount else x[:2]
        pivots=x[:6] if self.mount else x[2:8]
        spans=self.lengths+x[-3:] if self.offset_spans else self.lengths
        return base,pivots,spans

    def initial(self,x):
        base,pivots,spans=self.geometry(x)
        a=self.origin;d=a+[spans[0],0.];g=a+[sum(spans[:2]),0.]
        return {'a':a.copy(),'b':a+base,'d':d,'g':g,'h':a+[sum(spans),0.],
                'c':d+pivots[:2],'e':a+pivots[2:4],'f':g+pivots[4:6]}

    def parameters_from_document(self,document):
        p=initial_positions(document)
        x=np.r_[p['c']-p['d'],p['e']-p['a'],p['f']-p['g']]
        if not self.mount:x=np.r_[p['b']-p['a'],x]
        if self.offset_spans:
            spans=np.array([np.linalg.norm(p[b]-p[a]) for a,b in (('a','d'),('d','g'),('g','h'))])
            x=np.r_[x,spans-self.lengths]
        return x

    def motion(self,x,s=None):
        s=self.s if s is None else s
        points,margin=propagate(self.initial(x),s*self.maxima[0])
        return points,margin,joint_flexion(points)

    def triangle_shape(self,x):
        # Altitudes relative to the anatomical spans, plus all nine interior angles.
        _,pivots,spans=self.geometry(x)
        angles=[]
        for span,pivot in zip(spans,(pivots[2:4],pivots[:2],pivots[4:6])):
            triangle=np.array([[0.,0.],[span,0.],pivot])
            for i in range(3):
                u=triangle[(i+1)%3]-triangle[i];v=triangle[(i+2)%3]-triangle[i]
                angles.append(np.rad2deg(np.arccos(np.clip(u@v/max(np.linalg.norm(u)*np.linalg.norm(v),1e-12),-1,1))))
        return abs(pivots[[3,1,5]]),np.asarray(angles)

    def geometry_constraints(self,x):
        shape=self.config['design_geometry'];height,angle=self.triangle_shape(x)
        low,high=shape['AB_length_mm'];ab=np.linalg.norm(self.geometry(x)[0])
        return np.r_[height-shape['minimum_triangle_altitude_mm'],
                     angle-shape['minimum_triangle_angle_deg'],ab-low,high-ab]

    def residual(self,x):
        p,margin,angle=self.motion(x)
        target=self.s[:,None]*self.maxima
        return np.r_[((angle-target)/10).ravel(),np.minimum(np.diff(angle,axis=0),0).ravel()*3,
          np.minimum(angle,0).ravel()*3,np.maximum(angle-self.maxima,0).ravel()*3,
          np.maximum(-margin,0)/10,np.minimum(self.geometry_constraints(x),0)*5,
          np.maximum(self.config['acceptance']['minimum_nonadjacent_bone_clearance_mm']-bone_clearance(p),0),x*.00001, x[-3:]*.01 if self.offset_spans else []]

    def constraints(self,x):
        p,margin,angle=self.motion(x)
        return np.r_[margin/100,np.diff(angle,axis=0).ravel()+1e-8,
                     (angle+1e-6).ravel(),(self.maxima+.001-angle).ravel(),
                     (bone_clearance(p)-self.config['acceptance']['minimum_nonadjacent_bone_clearance_mm'])/10,
                     self.geometry_constraints(x)]

    def solve(self,seed):
        # Deterministic ground layouts and alternating E sides explore both assemblies.
        bases=[[-13.,-14.],[5.,12.],[-15.,15.],[-20.,-20.],
               [12.,-20.],[-5.,25.],[20.,15.],[-20.,25.]]
        initial=self.initial_guess(bases[seed%len(bases)],-1 if seed%2 else 1)
        if self.mount and seed:
            initial+=np.random.default_rng(seed).normal(0,2.,len(initial))
            initial=np.clip(initial,self.lower+.001,self.upper-.001)
        self.initial_vector=initial.copy()
        fit=least_squares(self.residual,initial,bounds=(self.lower,self.upper),
            max_nfev=self.config['solver']['fit_evaluations'],ftol=1e-10,xtol=1e-10,gtol=1e-9)
        self.history.append({'stage':'joint_tracking_fit','evaluations':fit.nfev,'cost':float(fit.cost),'success':bool(fit.success)})
        def loss(x):
            error=self.motion(x)[2]-self.s[:,None]*self.maxima
            return float(np.mean(error**2)+1e-8*np.sum(x*x)+(self.config['objective'].get('span_offset_penalty',0.)*np.mean(x[-3:]**2) if self.offset_spans else 0.))
        refined=minimize(loss,fit.x,method='SLSQP',bounds=list(zip(self.lower,self.upper)),
            constraints=[{'type':'ineq','fun':self.constraints}],
            options={'maxiter':self.config['solver']['refinement_iterations'],'ftol':1e-9})
        self.history.append({'stage':'constrained_joint_tracking','iterations':int(refined.nit),'success':bool(refined.success),'message':str(refined.message)})
        x=refined.x if self.constraints(refined.x).min()>-1e-5 else fit.x
        report=self.validate(x)[0]
        print(json.dumps({'design':'mechanism1','finger':self.finger,'start':seed,'initial_E_side':'above' if self.geometry(initial)[1][3]>0 else 'below',**report}),flush=True)
        return x

    def validate(self,x):
        s=np.linspace(0,1,self.config['solver']['validation_samples'])
        p,margin,angles=self.motion(x,s)
        errors=angles-s[:,None]*self.maxima
        initial=self.initial(x)
        closure=max(float(abs(np.linalg.norm(p[:,NAMES.index(a)]-p[:,NAMES.index(b)],axis=1)-np.linalg.norm(initial[a]-initial[b])).max()) for a,b in DIMENSION_PAIRS.values())
        clearance=float(bone_clearance(p).min())
        height,triangle_angles=self.triangle_shape(x)
        base,pivots,spans=self.geometry(x)
        report={'AB_length_mm':float(np.linalg.norm(base)),'B_position_mm':initial['b'].tolist(),
          'AB_vector_mm':base.tolist(),'A_position_mm':initial['a'].tolist(),
          'mechanical_spans_mm':dict(zip(('AD','DG','GH'),map(float,spans))),
          'span_offsets_mm':dict(zip(('AD','DG','GH'),map(float,spans-self.lengths))),
          'E_side_of_AD':'above' if pivots[3]>0 else 'below',
          'triangle_altitudes_mm':dict(zip(('ADE','DCG','GFH'),map(float,height))),
          'minimum_triangle_angle_deg':float(triangle_angles.min()),'samples':len(s),'maximum_tracking_error_deg':float(abs(errors).max()),
          'rms_tracking_error_deg':float(np.sqrt(np.mean(errors**2))),
          'end_flexion_deg':angles[-1].tolist(),'target_end_flexion_deg':self.maxima.tolist(),
          'minimum_joint_increment_deg':float(np.diff(angles,axis=0).min()),
          'minimum_flexion_deg':float(angles.min()),'maximum_curl_cap_overshoot_deg':float(np.maximum(angles-self.maxima,0).max()),
          'minimum_circle_height_squared_mm2':float(margin.min()),'maximum_dimension_error_mm':closure,
          'minimum_nonadjacent_bone_clearance_mm':clearance,'fixed_AB_motion_mm':float(abs(p[:,:2]-p[0,:2]).max()),
          'straight_start_error_deg':float(abs(angles[0]).max())}
        tolerance=self.config['acceptance']
        report['accepted']=bool(report['maximum_tracking_error_deg']<=tolerance['maximum_tracking_error_deg'] and
            report['minimum_joint_increment_deg']>=-1e-5 and report['minimum_flexion_deg']>=-1e-5 and
            report['maximum_curl_cap_overshoot_deg']<=.02 and margin.min()>1e-6 and closure<1e-7 and
            clearance>=tolerance['minimum_nonadjacent_bone_clearance_mm']-1e-5 and
            self.geometry_constraints(x).min()>=-1e-5 and np.all(x>=self.lower-1e-5) and np.all(x<=self.upper+1e-5))
        return report,s,p,angles

    def document(self,x,version,report=None):
        doc=copy.deepcopy(self.source);points=self.initial(x)
        doc['mechanism'].update(id=f'mechanism1_{self.finger}_{version}',name=f'Mecha1 {self.finger} — human-like downward curl',
            status='accepted_sampled_finger_motion' if report and report['accepted'] else 'unvalidated_finger_motion')
        base,pivots,spans=self.geometry(x)
        doc['mechanism']['notes']=['AB fixed during motion; ADE driven clockwise at A.',
            'Shared AB is normal to the palm; A is elevated above the MCP.' if self.mount else 'AB geometry optimized independently for this historical mounting mode.',
            'Mechanical AD/DG/GH spans may differ from measured human phalanges by bounded offsets.' if self.offset_spans else 'AD/DG/GH are fixed anatomical reference spans.',
            'C, E and F are optimized; E may lie on either side of AD.',
            'ADE, DCG and GFH remain distinct rigid triangles; BC and EF are constant-length rods.']
        for node in doc['nodes']:
            node['initial_position_mm']=points[node['id']].tolist();node['layout']=(points[node['id']]/14).tolist()
        for row in doc['dimensions']:
            a,b=row['nodes'];row['value']=float(np.linalg.norm(points[a]-points[b]))
            row['optimizable']=(not self.mount) if row['id']=='L_ab' else self.offset_spans if row['id'] in ('L_ad','L_dg','L_gh') else True
            row['value_source']=('shared_mount_setting' if self.mount else 'optimized_ground') if row['id']=='L_ab' else ('anatomical_reference_plus_offset' if self.offset_spans else 'fixed_anatomical_span') if row['id'] in ('L_ad','L_dg','L_gh') else 'joint_motion_synthesis'
        # A narrow support bar avoids drawing a fourth finger-like triangle.
        normal=np.array([-base[1],base[0]])/np.linalg.norm(base)*2.
        doc['display']['ground_vertices_mm']=[(points[n]+sign*normal).tolist() for n,sign in (('a',1),('b',1),('b',-1),('a',-1))]
        doc['finger_motion']={'finger':self.finger,'curl_limit':self.cap,'target_end_flexion_deg':self.maxima.tolist(),
            'phalanx_lengths_mm':dict(zip(('proximal','middle','distal'),map(float,self.lengths))),
            'body_chain':['input_body','central_body','distal_body'],'bone_nodes':[['a','d'],['d','g'],['g','h']],
            'positive_flexion':'clockwise_downward','objective':'human_joint_flexion_tracking'}
        doc['finger_motion']['mechanical_spans_mm']=dict(zip(('AD','DG','GH'),map(float,spans)))
        doc['finger_motion']['span_offsets_mm']=dict(zip(('AD','DG','GH'),map(float,spans-self.lengths)))
        if self.mount:
            doc['mounting']=copy.deepcopy(self.mount)
            doc['finger_motion']['human_MCP_position_mm']=[0.,0.]
            doc['finger_motion']['mounting_note']='A is aligned in x with MCP and elevated in y; anatomical joints and mechanical pivots are distinct.'
        q=np.linspace(0,float(self.maxima[0]),self.config['solver']['validation_samples'])
        doc['optimization_provenance']={'version':version,'design_adapter':'mechanism1',
            'objective':'human_joint_flexion_tracking','accepted':bool(report and report['accepted']),
            'prescribed_input_schedule_deg':q.tolist(),'terminal_input_deg':float(q[-1]),'global_optimum_certified':False}
        doc['analysis']['workspace_sweep'].update(q_min_deg=0.,q_max_deg=float(q[-1]),steps=len(q))
        return doc


def run_finger_optimization(config,version,output=None,fingers=None,starts=None,iterations=None,resume=False):
    validate_finger_configuration(config)
    config=copy.deepcopy(config)
    if iterations:
        config['solver']['fit_evaluations']=iterations;config['solver']['refinement_iterations']=iterations
    destination=Path(output or ROOT/'designs/mechanism_1/candidates'/version).resolve()
    manifest_path=destination/'manifest.yaml'
    manifest=yaml.safe_load(manifest_path.read_text()) if manifest_path.exists() else {}
    entries=manifest.get('candidates',{})
    selected=fingers or list(config['curl_limits'])
    for finger in selected:
        if (destination/finger/'mechanism.yaml').exists() and not resume:raise ValueError(f'{finger} already exists; use --resume to rerun')
    failed=[]
    for finger in selected:
        best=None;trials=[]
        for seed in range(starts or config['solver']['starts']):
            fit=HumanFingerOptimizer(finger,config);x=fit.solve(seed);report=fit.validate(x)[0]
            trials.append({'start':seed,'initial_parameters':fit.initial_vector.tolist(),'validation':report,'solver_history':fit.history})
            rank=(not report['accepted'],report['maximum_tracking_error_deg'])
            if best is None or rank<best[0]:best=(rank,fit,x,report)
        _,fit,x,report=best;folder=destination/finger
        result={'design':'mechanism1','finger':finger,'version':version,'objective':'human_joint_flexion_tracking',
                'status':'accepted_sampled_finger_motion' if report['accepted'] else 'rejected_finger_motion',
                'validation':report,'trials':trials,'global_optimum_certified':False,'scope':'Sampled planar finger joint motion; no force/load claim.'}
        inputs={'availability':'frozen_input_snapshot','configuration':config,
                'reference_definition':file_record(ROOT/config['definition']),'anatomy':file_record(ROOT/config['hand_definition']),
                'optimizer_source':file_record(Path(__file__)),'kinematics_source':file_record(ROOT/'src/analysis/mechanism1.py'),
                'coordinate_order':fit.coordinate_order,
                'initial_parameters':fit.initial_vector.tolist(),'ground_design':'shared_palm_normal' if fit.mount else 'independently_optimized_AB'}
        write_outputs(folder,fit.document(x,version,report),result,inputs,fit.document(fit.initial_vector,version))
        write_yaml(folder/'input/anatomy.yaml',fit.anatomy);write_yaml(folder/'input/optimization.yaml',config)
        write_yaml(folder/'output/solver_history.yaml',fit.history)
        entries[finger]={'definition':f'{finger}/mechanism.yaml','input':f'{finger}/input','output':f'{finger}/output',
                         'analysis':'analysis','accepted':report['accepted']}
        if not report['accepted']:failed.append(finger)
    write_yaml(manifest_path,{'version':version,'design':'mechanism1','objective':'human_joint_flexion_tracking',
        'updated_at_utc':datetime.now(timezone.utc).isoformat(),'status':'accepted_sampled_finger_motion' if all(e['accepted'] for e in entries.values()) else 'contains_rejected_candidates',
        'analysis':'analysis','motion':'analysis/motion.gif','candidates':entries})
    from finger_analysis import run_finger_version_analysis
    run_finger_version_analysis(destination,gif_frames=config['analysis']['gif_frames'])
    print(json.dumps({'output':str(destination),'accepted':[f for f in selected if f not in failed],'rejected':failed}),flush=True)
    return 2 if failed else 0
