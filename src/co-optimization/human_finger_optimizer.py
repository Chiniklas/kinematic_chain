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
    if config.get('fixed_parameters',{}).get('serial_spans')!='anatomical_phalanx_lengths':raise ValueError('AD/DG/GH must use fixed anatomical lengths')
    if set(config['curl_limits'])!={'index','middle','ring','little'} or any(not 0<float(v)<=1 for v in config['curl_limits'].values()):raise ValueError('Invalid finger curl caps')
    geometry=config['design_geometry']
    if not 0<geometry['AB_length_mm'][0]<geometry['AB_length_mm'][1]:raise ValueError('Invalid AB design bounds')
    if geometry['minimum_triangle_altitude_mm']<=0 or not 0<geometry['minimum_triangle_angle_deg']<60:raise ValueError('Invalid triangle shape limits')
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
        self.base=initial_positions(self.source)['b']-initial_positions(self.source)['a']
        self.s=np.linspace(0,1,config['solver']['collocation_samples'])
        self.q=self.s*self.maxima[0]
        size=float(self.lengths[0]);distal=float(self.lengths[2])
        self.lower=np.array([-60.,-60.,-2*size,-2*size,-size,-2*size,-2*distal,-2*distal])
        self.upper=np.array([60.,60.,2*size,2*size,2.5*size,2*size,2*distal,2*distal])
        self.history=[]
        self.seed=self.initial_guess()

    def initial_guess(self,base=None,side=1):
        base=self.base if base is None else np.asarray(base,float)
        # Linear constant-BC closure fit to the desired middle-segment headings.
        theta=-np.deg2rad(self.q)
        theta2=-np.deg2rad(self.s*(self.maxima[0]+self.maxima[1]))
        d=np.c_[np.cos(theta),np.sin(theta)]*self.lengths[0]
        zero=np.array([self.lengths[0],0.])-base
        rows=np.c_[np.sum((d-base)*np.c_[np.cos(theta2),np.sin(theta2)],axis=1),
                   np.sum((d-base)*np.c_[-np.sin(theta2),np.cos(theta2)],axis=1)]
        c=np.linalg.lstsq(2*(rows-zero),np.sum(zero*zero)-np.sum((d-base)**2,axis=1),rcond=None)[0]
        return np.clip(np.r_[base,c,[.6*self.lengths[0],side*10.],[.4*self.lengths[2],-side*10.]],self.lower+.01,self.upper-.01)

    def initial(self,x):
        d=np.array([self.lengths[0],0.]);g=np.array([sum(self.lengths[:2]),0.])
        return {'a':np.zeros(2),'b':np.array(x[:2],copy=True),'d':d,'g':g,'h':np.array([sum(self.lengths),0.]),
                'c':d+x[2:4],'e':np.array(x[4:6],copy=True),'f':g+x[6:8]}

    def motion(self,x,s=None):
        s=self.s if s is None else s
        points,margin=propagate(self.initial(x),s*self.maxima[0])
        return points,margin,joint_flexion(points)

    def triangle_shape(self,x):
        # Altitudes relative to the anatomical spans, plus all nine interior angles.
        angles=[]
        for span,pivot in zip(self.lengths,(x[4:6],x[2:4],x[6:8])):
            triangle=np.array([[0.,0.],[span,0.],pivot])
            for i in range(3):
                u=triangle[(i+1)%3]-triangle[i];v=triangle[(i+2)%3]-triangle[i]
                angles.append(np.rad2deg(np.arccos(np.clip(u@v/max(np.linalg.norm(u)*np.linalg.norm(v),1e-12),-1,1))))
        return abs(x[[5,3,7]]),np.asarray(angles)

    def geometry_constraints(self,x):
        shape=self.config['design_geometry'];height,angle=self.triangle_shape(x)
        low,high=shape['AB_length_mm'];ab=np.linalg.norm(x[:2])
        return np.r_[height-shape['minimum_triangle_altitude_mm'],
                     angle-shape['minimum_triangle_angle_deg'],ab-low,high-ab]

    def residual(self,x):
        p,margin,angle=self.motion(x)
        target=self.s[:,None]*self.maxima
        return np.r_[((angle-target)/10).ravel(),np.minimum(np.diff(angle,axis=0),0).ravel()*3,
          np.minimum(angle,0).ravel()*3,np.maximum(angle-self.maxima,0).ravel()*3,
          np.maximum(-margin,0)/10,np.minimum(self.geometry_constraints(x),0)*5,
          np.maximum(self.config['acceptance']['minimum_nonadjacent_bone_clearance_mm']-bone_clearance(p),0),x*.00001]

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
        self.initial_vector=initial.copy()
        fit=least_squares(self.residual,initial,bounds=(self.lower,self.upper),
            max_nfev=self.config['solver']['fit_evaluations'],ftol=1e-10,xtol=1e-10,gtol=1e-9)
        self.history.append({'stage':'joint_tracking_fit','evaluations':fit.nfev,'cost':float(fit.cost),'success':bool(fit.success)})
        def loss(x):
            error=self.motion(x)[2]-self.s[:,None]*self.maxima
            return float(np.mean(error**2)+1e-8*np.sum(x*x))
        refined=minimize(loss,fit.x,method='SLSQP',bounds=list(zip(self.lower,self.upper)),
            constraints=[{'type':'ineq','fun':self.constraints}],
            options={'maxiter':self.config['solver']['refinement_iterations'],'ftol':1e-9})
        self.history.append({'stage':'constrained_joint_tracking','iterations':int(refined.nit),'success':bool(refined.success),'message':str(refined.message)})
        x=refined.x if self.constraints(refined.x).min()>-1e-5 else fit.x
        report=self.validate(x)[0]
        print(json.dumps({'design':'mechanism1','finger':self.finger,'start':seed,'initial_E_side':'above' if initial[5]>0 else 'below',**report}),flush=True)
        return x

    def validate(self,x):
        s=np.linspace(0,1,self.config['solver']['validation_samples'])
        p,margin,angles=self.motion(x,s)
        errors=angles-s[:,None]*self.maxima
        initial=self.initial(x)
        closure=max(float(abs(np.linalg.norm(p[:,NAMES.index(a)]-p[:,NAMES.index(b)],axis=1)-np.linalg.norm(initial[a]-initial[b])).max()) for a,b in DIMENSION_PAIRS.values())
        clearance=float(bone_clearance(p).min())
        height,triangle_angles=self.triangle_shape(x)
        report={'AB_length_mm':float(np.linalg.norm(x[:2])),'B_position_mm':x[:2].tolist(),
          'E_side_of_AD':'above' if x[5]>0 else 'below',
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
            self.geometry_constraints(x).min()>=-1e-5)
        return report,s,p,angles

    def document(self,x,version,report=None):
        doc=copy.deepcopy(self.source);points=self.initial(x)
        doc['mechanism'].update(id=f'mechanism1_{self.finger}_{version}',name=f'Mecha1 {self.finger} — human-like downward curl',
            status='accepted_sampled_finger_motion' if report and report['accepted'] else 'unvalidated_finger_motion')
        doc['mechanism']['notes']=['AB fixed; ADE driven clockwise at A. AD, DG and GH are fixed anatomical finger spans.',
            'B and auxiliary pivots C, E and F are optimized; E may lie on either side of AD.',
            'ADE, DCG and GFH remain distinct rigid triangles; BC and EF are constant-length rods.']
        for node in doc['nodes']:
            node['initial_position_mm']=points[node['id']].tolist();node['layout']=(points[node['id']]/14).tolist()
        for row in doc['dimensions']:
            a,b=row['nodes'];row['value']=float(np.linalg.norm(points[a]-points[b]))
            row['optimizable']=row['id'] not in ('L_ad','L_dg','L_gh')
            row['value_source']='optimized_ground' if row['id']=='L_ab' else 'joint_motion_synthesis' if row['optimizable'] else 'fixed_anatomical_span'
        # A narrow support bar avoids drawing a fourth finger-like triangle.
        normal=np.array([-points['b'][1],points['b'][0]])/np.linalg.norm(points['b'])*2.
        doc['display']['ground_vertices_mm']=[(points[n]+sign*normal).tolist() for n,sign in (('a',1),('b',1),('b',-1),('a',-1))]
        doc['finger_motion']={'finger':self.finger,'curl_limit':self.cap,'target_end_flexion_deg':self.maxima.tolist(),
            'phalanx_lengths_mm':dict(zip(('proximal','middle','distal'),map(float,self.lengths))),
            'body_chain':['input_body','central_body','distal_body'],'bone_nodes':[['a','d'],['d','g'],['g','h']],
            'positive_flexion':'clockwise_downward','objective':'human_joint_flexion_tracking'}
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
                'coordinate_order':['B_x','B_y','C_local_x','C_local_y','E_x','E_y','F_local_x','F_local_y'],
                'initial_parameters':fit.initial_vector.tolist(),'ground_design':'B optimized; A and B stationary during each motion'}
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
