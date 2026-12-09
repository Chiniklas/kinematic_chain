"""Bounded side-mounted Mecha1 with direct distal-midpoint pin and passive hand limits."""
import copy,json
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
import yaml
from scipy.optimize import least_squares,minimize
from scipy.interpolate import PchipInterpolator
from human_finger_optimizer import HumanFingerOptimizer,ROOT
from candidate_io import write_outputs,write_yaml,file_record
from mechanism1 import propagate,NAMES,DIMENSION_PAIRS,_circle


from side_mount import passive_hand,solve_passive_hand,palm_clearances
from human_measurement import load_measurements


class SideMountOptimizer(HumanFingerOptimizer):
    def __init__(self,finger,config):
        super().__init__(finger,config)
        self.n=len(self.s)
        self.attachment_fraction=(1.-config['attachment']['distance_from_tip_mm']/self.lengths[2]) if 'distance_from_tip_mm' in config['attachment'] else config['attachment']['longitudinal_fraction']
        lp,lm,ld=self.lengths
        offset=float(config['design_geometry']['maximum_auxiliary_offset_mm'])
        self.lower[:6]=[-lm,-offset,0.,-offset,-ld,-offset]
        self.upper[:6]=[lm,offset,lp,offset,ld,offset]
        self.origin[0]=float(config['mounting'].get('A_forward_mm',0.))
        if config['design_geometry'].get('E_side_of_AD')=='upper':
            self.lower[3]=float(config['design_geometry']['minimum_triangle_altitude_mm'])
        self.palm_collision=config.get('palm_collision')
        self.palm_model=copy.deepcopy(self.anatomy['palm'])
        if self.palm_collision and self.palm_collision.get('shape')=='hand_model_sagittal_box':
            records,_=load_measurements(ROOT)
            root_x=next(row['root_x_mm'] for row in records if row['finger']==finger)
            self.palm_model.update(front_x_mm=-root_x,top_y_mm=0.,source='existing rounded 3D palm bounding rectangle, expressed relative to this MCP')
        self.cache=None

    def initial(self,x):
        return self._document_positions if hasattr(self,'_document_positions') else super().initial(x)

    def attributes(self,x):
        key=np.asarray(x).tobytes()
        if self.cache is not None and key==self.cache[0]:return self.cache[1]
        angles=x[9:9+3*self.n].reshape(self.n,3)
        hand_angles=np.vstack((np.zeros(3),x[9+3*self.n:].reshape(self.n-2,3),self.maxima))
        heading=-np.deg2rad(angles);rotation=np.exp(1j*heading)
        base,pivots,spans=self.geometry(x[:9]);a=complex(*self.origin);b=a+complex(*base)
        d=a+spans[0]*rotation[:,0];e=a+complex(*pivots[2:4])*rotation[:,0]
        g=d+spans[1]*rotation[:,1];c=d+complex(*pivots[:2])*rotation[:,1]
        h=g+spans[2]*rotation[:,2];f=g+complex(*pivots[4:6])*rotation[:,2]
        z=np.stack([np.full(len(d),a),np.full(len(d),b),c,d,e,f,g,h],axis=1)
        p=np.stack((z.real,z.imag),axis=-1)
        hand,target=passive_hand(self.lengths,hand_angles,self.attachment_fraction)
        q=angles[:,0]-angles[0,0]
        bc=abs(c-b);ef=abs(f-e)
        cross1=np.imag(np.conj(b-d)*(c-d));cross2=np.imag(np.conj(g-e)*(f-e))
        margin=np.r_[(np.sign(cross1[0]) or 1)*cross1,(np.sign(cross2[0]) or 1)*cross2]
        result=(p,angles,hand_angles,hand,target,q,np.r_[bc-bc[0],ef-ef[0]],margin)
        self.cache=(key,result);return result

    def tip_velocity(self,p):
        a,b,c,d,e,f,g,h=(complex(*v) for v in p[0])
        dot=lambda u,v:float(np.real(np.conj(u)*v))
        vd=-1j*(d-a);ve=-1j*(e-a)
        denom1=dot(c-b,-1j*(c-d));omega2=-dot(c-b,vd)/(denom1 if abs(denom1)>1e-8 else 1e-8)
        vg=vd-1j*(g-d)*omega2
        denom2=dot(f-e,-1j*(f-g));omega3=-dot(f-e,vg-ve)/(denom2 if abs(denom2)>1e-8 else 1e-8)
        vh=vg-1j*(h-g)*omega3
        return vh

    def equality(self,x):
        p,angles,_,_,target,_,loops,_=self.attributes(x)
        return np.r_[(p[:,7]-target).ravel()/20,loops.reshape(2,-1)[:,1:].ravel()/20,
                     angles[0,0]/20,self.tip_velocity(p).real/20]

    def inequality(self,x):
        p,angles,hand,_,_,q,_,margin=self.attributes(x)
        palm=(palm_clearances(p,self.palm_model,self.palm_collision).min(axis=1)-self.palm_collision['fitting_clearance_mm'])/10 if self.palm_collision else np.array([])
        arm=np.r_[np.linalg.norm(p[:,1]-p[:,3],axis=1),np.linalg.norm(p[:,6]-p[:,4],axis=1)]
        branch=(margin/np.maximum(arm,1e-12)-self.config['acceptance']['minimum_circle_height_mm'])/20 if 'minimum_circle_height_mm' in self.config['acceptance'] else np.array([])
        return np.r_[palm,branch,self.geometry_constraints(x[:9])/10,margin/100-1e-5,
                     np.diff(q)/20-1e-5,(110-q)/20,
                     np.diff(hand,axis=0).ravel()/20+1e-8]

    def objective(self,x):
        _,pivots,_=self.geometry(x[:9])
        _,_,hand,_,_,_,_,_=self.attributes(x)
        # Compact mechanism; hand interpolation is a weak path selector, not actuation.
        compact=np.sum((pivots/np.repeat([self.lengths[1],self.lengths[0],self.lengths[2]],2))**2)
        natural=np.mean((hand/self.maxima-self.s[:,None])**2)
        smooth=np.mean(np.diff(hand/self.maxima,2,axis=0)**2)
        weights=self.config['objective']
        return float(weights['compactness_weight']*compact+weights['passive_path_preference_weight']*natural+weights['passive_path_smoothing_weight']*smooth+weights['span_offset_penalty']*np.mean(x[6:9]**2))

    def residual(self,x):
        eq=self.equality(x);ineq=self.inequality(x)
        _,pivots,_=self.geometry(x[:9]);hand=self.attributes(x)[2]
        return np.r_[eq*100,np.minimum(ineq,0)*100,pivots*.0005,
                     (hand/self.maxima-self.s[:,None]).ravel()*.05]

    def solve_side(self,seed):
        rng=np.random.default_rng(seed)
        patterns=[[-8,-10,.6*self.lengths[0],10,-5,-10],[-5,10,.5*self.lengths[0],12,5,10],[-12,-8,.7*self.lengths[0],-10,0,12],[-5,12,.6*self.lengths[0],10,5,-12]]
        geometry=np.r_[patterns[seed%4],np.zeros(3)].astype(float)
        if seed>=4:geometry[:6]+=rng.normal(0,2,6)
        geometry=np.clip(geometry,self.lower+.0001,self.upper-.0001)
        hand_angles=self.s[:,None]*self.maxima
        _,target=passive_hand(self.lengths,hand_angles,self.attachment_fraction)
        factor=[1.,.85,1.1,1.][seed%4]
        q1=self.s*self.maxima[0]*factor
        a=complex(*self.origin);d=a+self.lengths[0]*np.exp(-1j*np.deg2rad(q1));h=target[:,0]+1j*target[:,1]
        g,_=_circle(d,h,self.lengths[1],self.lengths[2],1 if seed%2==0 else -1)
        q2=-np.rad2deg(np.unwrap(np.angle(g-d)));q3=-np.rad2deg(np.unwrap(np.angle(h-g)))
        angles=np.c_[q1,q2,q3]
        x=np.r_[geometry,angles.ravel(),hand_angles[1:-1].ravel()]
        bounds=self.config['design_geometry']['absolute_heading_bounds_deg']
        lower=np.r_[self.lower,np.tile([bounds[k][0] for k in ('AD','DG','GH')],self.n),np.zeros(3*(self.n-2))]
        upper=np.r_[self.upper,np.tile([bounds[k][1] for k in ('AD','DG','GH')],self.n),np.tile(self.maxima,self.n-2)]
        x=np.clip(x,lower+1e-8,upper-1e-8)
        warm=self.config['solver'].get('initial_state_by_finger',{}).get(self.finger)
        if seed==0 and warm is not None:
            warm=np.asarray(warm,float)
            if warm.shape!=x.shape:raise ValueError('Warm-start side-mount grid does not match configuration')
            x=np.clip(warm,lower+1e-8,upper-1e-8)
        self.initial_vector=x.copy()
        fit=least_squares(self.residual,x,bounds=(lower,upper),max_nfev=self.config['solver']['fit_evaluations'],ftol=1e-8,xtol=1e-8,gtol=1e-8)
        x=fit.x
        print(json.dumps({'finger':self.finger,'start':seed,'stage':'fit','equality':float(abs(self.equality(x)).max()),'constraint':float(self.inequality(x).min())}),flush=True)
        constraints=[{'type':'eq','fun':self.equality},{'type':'ineq','fun':self.inequality}]
        anchor=x.copy();scale=np.r_[np.full(9,20.),np.full(len(x)-9,45.)]
        feasibility=minimize(lambda z:float(np.sum(((z-anchor)/scale)**2)),x,method='SLSQP',bounds=list(zip(lower,upper)),constraints=constraints,options={'maxiter':self.config['solver']['refinement_iterations'],'ftol':1e-12})
        feasible=feasibility.x if abs(self.equality(feasibility.x)).max()<1e-7 and self.inequality(feasibility.x).min()>-1e-7 else x
        refined=minimize(self.objective,feasible,method='SLSQP',bounds=list(zip(lower,upper)),constraints=constraints,options={'maxiter':self.config['solver']['refinement_iterations'],'ftol':1e-11})
        candidates=[x,feasible,refined.x]
        ranked=[]
        for candidate in candidates:
            record=self.validate_side(candidate)[0]
            violation=record['maximum_H_pin_error_mm']+max(0.,-record['minimum_shape_constraint'])+int(not record['monotonic_input'])
            ranked.append(((not record['accepted'],record['compactness_objective'] if record['accepted'] else violation),candidate))
        x=min(ranked,key=lambda entry:entry[0])[1]
        self.history=[{'stage':'least_squares','nfev':int(fit.nfev),'success':bool(fit.success)},
                      {'stage':'hard_constraint_feasibility','iterations':int(feasibility.nit),'success':bool(feasibility.success),'message':str(feasibility.message)},
                      {'stage':'compactness_SLSQP','iterations':int(refined.nit),'success':bool(refined.success),'message':str(refined.message)}]
        report=self.validate_side(x)[0]
        print(json.dumps({'finger':self.finger,'start':seed,'stage':'dense',**report}),flush=True)
        return x

    def validate_side(self,x):
        p,angles,hand_angles,_,_,q,_,_=self.attributes(x)
        initial={n:p[0,j].copy() for j,n in enumerate(NAMES)}
        qq=PchipInterpolator(self.s,q)(np.linspace(0,1,1001))
        reference=PchipInterpolator(self.s,hand_angles,axis=0)(np.linspace(0,1,1001))
        pp,margin=propagate(initial,qq)
        solved,hand,error=solve_passive_hand(self.lengths,self.maxima,pp[:,7],reference,distal_fraction=self.attachment_fraction)
        rigid=max(float(abs(np.linalg.norm(pp[:,NAMES.index(a)]-pp[:,NAMES.index(b)],axis=1)-np.linalg.norm(initial[a]-initial[b])).max()) for a,b in DIMENSION_PAIRS.values())
        report={'samples':1001,'maximum_H_pin_error_mm':float(error.max()),'minimum_hand_joint_increment_deg':float(np.diff(solved,axis=0).min()),
                'maximum_hand_joint_increment_deg':float(np.diff(solved,axis=0).max()),'minimum_hand_flexion_deg':float(solved.min()),'maximum_hand_limit_overshoot_deg':float(np.maximum(solved-self.maxima,0).max()),
                'input_range_deg':[float(qq[0]),float(qq[-1])],'monotonic_input':bool(np.diff(qq).min()>0),
                'minimum_circle_height_squared_mm2':float(margin.min()),'maximum_rigid_dimension_error_mm':rigid,
                'initial_hand_deg':solved[0].tolist(),'final_hand_deg':solved[-1].tolist(),'target_hand_end_deg':self.maxima.tolist(),
                'minimum_shape_constraint':float(self.geometry_constraints(x[:9]).min()),'compactness_objective':self.objective(x)}
        if self.palm_collision:
            report['minimum_palm_clearance_mm']=float(palm_clearances(pp,self.palm_model,self.palm_collision).min())
            report['E_upper_altitude_mm']=float(x[3])
            report['A_forward_mm']=float(self.origin[0])
        report['accepted']=bool(error.max()<1e-5 and np.diff(solved,axis=0).min()>-1e-5 and np.diff(solved,axis=0).max()<self.config['acceptance']['maximum_validation_joint_step_deg'] and solved.min()>-1e-6 and np.max(solved-self.maxima)<1e-5 and
            np.max(abs(solved[0]))<1e-5 and np.max(abs(solved[-1]-self.maxima))<1e-5 and margin.min()>1e-6 and rigid<1e-7 and
            report['minimum_shape_constraint']>-1e-5 and np.diff(qq).min()>0 and abs(self.tip_velocity(p).real)<1e-4)
        if 'minimum_circle_height_mm' in self.config['acceptance']:
            report['accepted']=bool(report['accepted'] and margin.min()>=self.config['acceptance']['minimum_circle_height_mm']**2-1e-5)
        if self.palm_collision:
            report['accepted']=bool(report['accepted'] and report['minimum_palm_clearance_mm']>=self.palm_collision['acceptance_clearance_mm']-1e-7 and x[3]>=self.config['design_geometry']['minimum_triangle_altitude_mm']-1e-7)
        return report,qq,solved,pp,hand



def validate_side_configuration(config):
    if config.get('schema_version')!=1 or config.get('design')!='mechanism1':raise ValueError('Invalid side-mount configuration')
    if config['objective']['primary']!='minimize_side_mount_size':raise ValueError('Invalid side-mount objective')
    attachment=config.get('attachment',{})
    if any(attachment.get(k)!=v for k,v in {'type':'direct_revolute','mechanism_node':'h','hand_segment':'distal','frame':'joint_centerline_side_view'}.items()):raise ValueError('Side mounting requires a direct revolute H pin on the distal phalanx')
    if 'distance_from_tip_mm' in attachment:
        if attachment['distance_from_tip_mm']!=10.:raise ValueError('This trial requires H exactly 10 mm from the fingertip')
    elif attachment.get('longitudinal_fraction')!=.5:raise ValueError('Historical side attachment must be the distal midpoint')
    if config['mounting']['A_hover_mm']!=10. or config['mounting']['AB_length_mm']!=20.:raise ValueError('Retain the shared AB and A hover for this trial')
    if config['solver']['validation_samples']!=1001:raise ValueError('The side-mount validation step bound is defined on 1,001 poses')
    if config['design_geometry']['maximum_auxiliary_offset_mm']<=0:raise ValueError('Auxiliary pivot offset must be positive')
    if config.get('palm_collision'):
        if config['mounting'].get('A_forward_mm',0.)<0 or config['design_geometry'].get('E_side_of_AD')!='upper':raise ValueError('Palm-safe trial requires a forward shared AB mount and E above AD')
        if config['palm_collision']['acceptance_clearance_mm']<=0:raise ValueError('Require positive palm clearance')
    if not config['passive_hand']['forbid_hyperextension'] or not config['passive_hand']['monotonic_flexion']:raise ValueError('Passive hand anatomical limits and monotonic flexion are required')


def side_document(fit,x,version,validation=None):
    p=fit.attributes(x)[0]
    fit._document_positions={n:p[0,j].copy() for j,n in enumerate(NAMES)}
    report=validation[0] if validation else None
    doc=fit.document(x[:9],version,report)
    del fit._document_positions
    if validation:_,q,hand_angles,_,_=validation
    else:
        attrs=fit.attributes(x);q=attrs[5];hand_angles=attrs[2]
    doc['mechanism'].update(name=f'{version} Mecha1 {fit.finger} · side-mounted H pin',status='accepted_sampled_side_pin' if report and report['accepted'] else 'unvalidated_side_pin' if report is None else 'rejected_side_pin')
    doc['mechanism']['notes']=['AB=20 mm shared; A remains 10 mm above the human MCP.',
        'H is pinned directly to a recorded location on the distal phalanx with a revolute joint; there is no HI rod.',
        'Side mounting permits projected overlap with the hand. Input power and motor transmission are excluded.',
        'Hand joints are passive, bounded by anatomy, monotonic and nonnegative. No fixed DIP/PIP ratio is imposed.',
        'One passive hand freedom remains; the recorded path is a compatible branch, not a unique equilibrium claim.']
    doc['mechanism']['notes'][0]=f"AB=20 mm shared; A is {fit.origin[0]:g} mm forward and 10 mm above the human MCP."
    doc['finger_motion']['mounting_note']='Mechanical A/B are offset from anatomical MCP; common mounting coordinates are recorded in mounting.'
    if fit.palm_collision:
        doc['mechanism']['notes'].append('E stays above AD in its body frame; finite rods and filled plates must clear the palm capsule throughout travel.')
    for node in doc['nodes']:
        if node['id']=='h':node.update(kind='reference',external_joint_type='revolute',role='direct distal phalanx side pin')
    doc['finger_motion'].update(objective='minimize_side_mount_size',mechanical_initial_headings_deg=x[9:12].tolist(),reference='bounded compatible passive hand path')
    doc['side_mount_attachment']={'type':'direct_revolute','mechanism_node':'h','hand_segment':'distal','longitudinal_fraction':float(fit.attachment_fraction),
        'distance_from_tip_mm':float(fit.lengths[2]*(1.-fit.attachment_fraction)),
        'frame':'joint_centerline_side_view','projected_overlap_allowed':True,'HI_present':False,
        'human_widths_mm':copy.deepcopy(fit.anatomy['phalanx_widths_mm']),'palm':copy.deepcopy(fit.palm_model),
        'passive_hand_freedom_remaining':1,'fixed_DIP_PIP_ratio':False,'equilibrium_model':'not_specified',
        'path_selector':'least-change monotonic inverse kinematics inside anatomical joint limits'}
    doc['mechanism']['notes'].append(f"H is {fit.lengths[2]*(1.-fit.attachment_fraction):g} mm from the fingertip along the distal phalanx.")
    if fit.palm_collision:doc['side_mount_attachment']['palm_collision']=copy.deepcopy(fit.palm_collision)
    doc['optimization_provenance'].update(objective='minimize_side_mount_size',accepted=bool(report and report['accepted']),
        prescribed_input_schedule_deg=q.tolist(),passive_hand_angles_deg=hand_angles.tolist(),
        terminal_input_deg=float(q[-1]),hand_motion_feasible=bool(report and report['accepted']),
        intended_workspace_mapping='direct_distal_pin_with_bounded_passive_hand',
        maximum_pin_error_mm=report.get('maximum_H_pin_error_mm') if report else None,
        projected_hand_clearance_required=False,unique_passive_hand_state=False)
    doc['analysis']['workspace_sweep'].update(q_min_deg=0.,q_max_deg=float(q[-1]),steps=len(q))
    return doc


def run_side_optimization(config,version,output=None,fingers=None,starts=None,iterations=None,resume=False):
    validate_side_configuration(config);config=copy.deepcopy(config)
    if iterations:config['solver']['fit_evaluations']=iterations;config['solver']['refinement_iterations']=iterations
    destination=Path(output or ROOT/'designs/mechanism_1/candidates'/version).resolve()
    manifest_path=destination/'manifest.yaml';manifest=yaml.safe_load(manifest_path.read_text()) if manifest_path.exists() else {}
    entries=manifest.get('candidates',{});selected=fingers or list(config['curl_limits'])
    for finger in selected:
        if (destination/finger/'mechanism.yaml').exists() and not resume:raise ValueError(f'{finger} already exists; use --resume')
    failed=[]
    for finger in selected:
        best=None;trials=[]
        start_seed=int(config['solver'].get('start_seed',0))
        for seed in range(start_seed,start_seed+(starts or config['solver']['starts'])):
            fit=SideMountOptimizer(finger,config);x=fit.solve_side(seed);validation=fit.validate_side(x);report=validation[0]
            trials.append({'start':seed,'validation':report,'solver_history':fit.history})
            violation=report['maximum_H_pin_error_mm']+max(0.,-report['minimum_shape_constraint'])+max(0.,-report['minimum_hand_joint_increment_deg'])+int(not report['monotonic_input'])
            rank=(not report['accepted'],report['compactness_objective'] if report['accepted'] else violation)
            if best is None or rank<best[0]:best=(rank,fit,x,validation)
            checkpoint=best
            write_yaml(destination/finger/'output/search_checkpoint.yaml',{'completed_starts':len(trials),'best_parameters':checkpoint[2].tolist(),'best_validation':checkpoint[3][0],'configuration':config,'trials':trials})
        _,fit,x,validation=best;report=validation[0];folder=destination/finger
        doc=side_document(fit,x,version,validation);initial=side_document(fit,fit.initial_vector,version)
        result={'design':'mechanism1','finger':finger,'version':version,'objective':'minimize_side_mount_size',
            'status':'accepted_sampled_side_pin' if report['accepted'] else 'rejected_side_pin','validation':report,'trials':trials,
            'global_optimum_certified':False,'scope':'Direct H side pin; bounded passive-compatible hand path, not unique passive equilibrium or layer/force validation.'}
        inputs={'availability':'frozen_input_snapshot','configuration':config,'anatomy':file_record(ROOT/config['hand_definition']),
            'reference_definition':file_record(ROOT/config['definition']),'optimizer_source':file_record(Path(__file__)),
            'core_geometry_source':file_record(ROOT/'src/co-optimization/human_finger_optimizer.py'),
            'kinematics_source':file_record(ROOT/'src/analysis/mechanism1.py'),'passive_hand_source':file_record(ROOT/'src/analysis/side_mount.py'),
            'geometry_coordinate_order':fit.coordinate_order,'pose_coordinate_order':['AD_clockwise','DG_clockwise','GH_clockwise','passive_hand_MCP','passive_hand_PIP','passive_hand_DIP'],
            'initial_parameters':fit.initial_vector.tolist(),'optimized_parameters':x.tolist()}
        write_outputs(folder,doc,result,inputs,initial);write_yaml(folder/'input/anatomy.yaml',fit.anatomy)
        write_yaml(folder/'input/palm_model.yaml',fit.palm_model)
        write_yaml(folder/'input/optimization.yaml',config);write_yaml(folder/'output/solver_history.yaml',fit.history)
        entries[finger]={'definition':f'{finger}/mechanism.yaml','input':f'{finger}/input','output':f'{finger}/output','analysis':'analysis','accepted':report['accepted']}
        if not report['accepted']:failed.append(finger)
        write_yaml(manifest_path,{'version':version,'design':'mechanism1','objective':'minimize_side_mount_size','updated_at_utc':datetime.now(timezone.utc).isoformat(),
            'status':'accepted_sampled_side_pin' if all(e['accepted'] for e in entries.values()) else 'contains_rejected_candidates','analysis':'analysis','motion':'analysis/motion.gif','candidates':entries})
    from finger_analysis import run_finger_version_analysis
    run_finger_version_analysis(destination,gif_frames=config['analysis']['gif_frames'])
    return 2 if failed else 0
