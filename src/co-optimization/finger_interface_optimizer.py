"""Constrained Mecha1/HI synthesis: free mechanical articulation, prescribed hand travel.

Direct pose coordinates avoid optimizing through impossible circle closures.
BC/EF/HI are equality constraints. Final validation independently replays the
A-H circle solver and solves exact fixed-HI closure over 1,001 hand poses.
"""
import copy,json
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
import yaml
from scipy.optimize import least_squares,minimize
from scipy.interpolate import PchipInterpolator
from human_finger_optimizer import HumanFingerOptimizer,bone_clearance,joint_flexion,ROOT
from mechanism1 import propagate,NAMES,DIMENSION_PAIRS,_circle
from finger_interface import attachment_geometry,hand_capsules,hand_clearances
from candidate_io import write_outputs,write_yaml,file_record


class FingerInterfaceOptimizer(HumanFingerOptimizer):
    def __init__(self, finger, config):
        super().__init__(finger, config)
        self.n = len(self.s)
        self.HI = float(config['fixed_parameters']['HI_mm'])
        self.hand, self.i, self.tangent, self.normal = attachment_geometry(self.lengths, self.maxima, self.s)
        self.widths = [self.anatomy['phalanx_widths_mm'][n] for n in ('proximal', 'middle', 'distal')]
        self.collision = config['collision_model']
        self.capsules = hand_capsules(self.lengths, self.maxima, self.s, self.widths, self.anatomy['palm'])
        self.cache = None

    def initial(self, x):
        return self._validation_initial if hasattr(self, '_validation_initial') else super().initial(x)

    def attributes(self, x, gradients=False):
        key = (np.asarray(x).tobytes(), gradients)
        if self.cache is not None and self.cache[0] == key:
            return self.cache[1]
        angles = x[9:].reshape(-1, 3)
        heading = -np.deg2rad(angles)
        rotation = np.exp(1j * heading)
        base, pivots, spans = self.geometry(x[:9])
        a = complex(*self.origin)
        b = a + complex(*base)
        d = a + spans[0] * rotation[:, 0]
        e = a + complex(*pivots[2:4]) * rotation[:, 0]
        g = d + spans[1] * rotation[:, 1]
        c = d + complex(*pivots[:2]) * rotation[:, 1]
        h = g + spans[2] * rotation[:, 2]
        f = g + complex(*pivots[4:6]) * rotation[:, 2]
        pos = np.stack([np.full(len(d), a), np.full(len(d), b), c, d, e, f, g, h], axis=1)
        p = np.stack([pos.real, pos.imag], axis=-1)

        def cross_complex(u, v):
            return np.imag(np.conj(u) * v)
        branch1 = cross_complex(b - d, c - d)
        branch2 = cross_complex(g - e, f - e)
        margin = np.r_[(np.sign(branch1[0]) or 1) * branch1, (np.sign(branch2[0]) or 1) * branch2]
        delta = p[:, 7] - self.i
        distance = np.maximum(np.linalg.norm(delta, axis=1), 1e-10)
        unit = delta / distance[:, None]
        tangent = np.sum(unit * self.tangent, axis=1)
        normal = np.sum(unit * self.normal, axis=1)
        clear = hand_clearances(p, self.i, self.capsules, self.collision, gradients=gradients).min(axis=1)
        result = (p, margin, angles[:, 0] - angles[0, 0], distance, tangent, normal, clear)
        self.cache = (key, result)
        return result

    def loop_error(self, p):
        bc = np.linalg.norm(p[:, 2] - p[:, 1], axis=1)
        ef = np.linalg.norm(p[:, 5] - p[:, 4], axis=1)
        return (bc - bc[0], ef - ef[0])

    def base_residual_hi(self, x, collision=False):
        p, margin, q, distance, tangent, normal, clear = self.attributes(x, gradients=collision)
        out = [30 * (distance - self.HI), [30 * (p[0, 7, 0] - self.i[0, 0])], 10 * tangent, 20 * np.minimum(normal - 0.05, 0), np.minimum(margin, 0) / 10, 20 * np.minimum(self.geometry_constraints(x[:9]), 0), 3 * np.minimum(np.diff(q) - 0.001, 0), np.minimum(bone_clearance(p) - 2.0, 0)]
        if collision:
            out.append(20 * np.minimum(clear - self.config['solver']['collocation_clearance_mm'], 0))
        out.extend([x[:6] * 1e-05, x[6:9] * 0.001])
        return np.concatenate([np.atleast_1d(v).ravel() for v in out])

    def base_equality_hi(self, x):
        p, _, _, distance, _, _, _ = self.attributes(x)
        return np.r_[(distance[1:] - self.HI) / self.HI, (p[0, 7, 0] - self.i[0, 0]) / 10]

    def base_validate_hi(self, x):
        s = np.linspace(0, 1, self.config['solver']['validation_samples'])
        q = PchipInterpolator(self.s, np.r_[0.0, x[9:]])(s)
        hand, i, tangent, normal = attachment_geometry(self.lengths, self.maxima, s)
        initial = self.initial(x[:9])
        for _ in range(20):
            p, margin = propagate(initial, q)
            error = np.linalg.norm(p[:, 7] - i, axis=1) - self.HI
            eps = 0.0001
            hp = propagate(initial, q + eps)[0][:, 7]
            hm = propagate(initial, q - eps)[0][:, 7]
            derivative = (np.linalg.norm(hp - i, axis=1) - np.linalg.norm(hm - i, axis=1)) / (2 * eps)
            q[1:] -= np.clip(error[1:] / np.where(abs(derivative[1:]) > 1e-08, derivative[1:], 1e-08), -0.4, 0.4)
        p, margin = propagate(initial, q)
        delta = p[:, 7] - i
        distance = np.maximum(np.linalg.norm(delta, axis=1), 1e-12)
        normal_side = np.sum(delta * normal, axis=1)
        angles = np.rad2deg(np.arcsin(np.clip(abs(np.sum(delta * tangent, axis=1)) / distance, 0, 1)))
        caps = hand_capsules(self.lengths, self.maxima, s, self.widths, self.anatomy['palm'])
        clearance = hand_clearances(p, i, caps, self.collision).min(axis=1)
        rigid = max((float(abs(np.linalg.norm(p[:, NAMES.index(a)] - p[:, NAMES.index(b)], axis=1) - np.linalg.norm(initial[a] - initial[b])).max()) for a, b in DIMENSION_PAIRS.values()))
        shapes = self.geometry_constraints(x[:9])
        report = {'samples': len(s), 'minimum_hand_clearance_mm': float(clearance.min()), 'maximum_HI_closure_error_mm': float(abs(distance - self.HI).max()), 'initial_normal_deviation_deg': float(angles[0]), 'maximum_normal_deviation_deg': float(angles.max()), 'rms_normal_deviation_deg': float(np.sqrt(np.mean(angles ** 2))), 'input_range_deg': [float(q[0]), float(q[-1])], 'monotonic_input': bool(np.diff(q).min() > 0), 'minimum_circle_height_squared_mm2': float(margin.min()), 'maximum_rigid_dimension_error_mm': rigid, 'minimum_shape_constraint': float(shapes.min()), 'intended_dorsal_side': bool(normal_side.min() > 0), 'mechanical_end_flexion_deg': joint_flexion(p)[-1].tolist(), 'human_end_flexion_deg': self.maxima.tolist()}
        report['accepted'] = bool(clearance.min() >= self.config['acceptance']['minimum_hand_clearance_mm'] - 1e-05 and abs(distance - self.HI).max() < 1e-05 and (angles[0] < 0.0001) and (margin.min() > 1e-06) and (rigid < 1e-07) and (shapes.min() > -1e-05) and (np.diff(q).min() > 0) and (q.min() >= -1e-06) and (q.max() <= self.config['solver']['maximum_input_deg']) and (normal_side.min() > 0) and (bone_clearance(p).min() >= 2 - 1e-05))
        return (report, q, s, p, i, angles, clearance)

    def constraints_hi(self, x):
        p, margin, q, distance, tangent, normal, clear = self.attributes(x)
        return np.r_[margin / 100, np.diff(q) / 20 - 1e-05, (self.config['solver']['maximum_input_deg']-q)/20, normal - 0.05, self.geometry_constraints(x[:9]) / 10, (bone_clearance(p) - 2) / 10, (clear - self.config['solver']['collocation_clearance_mm']) / 10]

    def residual_hi(self, x, collision=False):
        p = self.attributes(x, gradients=collision)[0]
        out = np.r_[self.base_residual_hi(x, False), 30 * np.array(self.loop_error(p)).ravel()]
        if collision:
            features = hand_clearances(p, self.i, self.capsules, self.collision, gradients=True)
            out = np.r_[out, 10 * np.minimum(features - self.config['solver']['collocation_clearance_mm'], 0).ravel()]
        return out

    def equality_hi(self, x):
        p = self.attributes(x)[0]
        return np.r_[self.base_equality_hi(x), [(p[0, 7, 1] - self.i[0, 1] - self.HI) / 10], np.array(self.loop_error(p))[:, 1:].ravel() / 20]

    def validate_hi(self, x):
        p = self.attributes(x)[0]
        self._validation_initial = {n: p[0, j].copy() for j, n in enumerate('abcdefgh')}
        q = x[9:].reshape(-1, 3)[:, 0]
        q = q - q[0]
        return self.base_validate_hi(np.r_[x[:9], q[1:]])

    def solve_hi(self, seed):
        rng = np.random.default_rng(seed)
        patterns = [[-12, -7, 25, 12, 0, 10], [-8, 10, 25, 12, 0, 10], [-12, -7, 25, -6, 0, 10], [-10, 12, 30, 18, -5, 12]]
        initial = np.r_[patterns[seed % 4], np.zeros(3)].astype(float)
        if seed >= 4:
            initial[:6] += rng.normal(0, 3, 6)
        initial = np.clip(initial, self.lower + 0.0001, self.upper - 0.0001)
        phase = [-20.0, -25.0, -30.0, -15.0][seed % 4]
        q1 = phase + (self.maxima[0] + 10 - phase) * self.s
        a = complex(*self.origin)
        h = self.i[:, 0] + 1j * self.i[:, 1] + self.HI * (self.normal[:, 0] + 1j * self.normal[:, 1])
        d = a + self.lengths[0] * np.exp(-1j * np.deg2rad(q1))
        g, _ = _circle(d, h, self.lengths[1], self.lengths[2], 1)
        q2 = -np.rad2deg(np.unwrap(np.angle(g - d)))
        q3 = -np.rad2deg(np.unwrap(np.angle(h - g)))
        angles = np.c_[q1, q2, q3]
        x = np.r_[initial, angles.ravel()]
        lower = np.r_[self.lower, np.tile([-65.0, -80.0, -80.0], self.n)]
        upper = np.r_[self.upper, np.tile([110.0, 230.0, 260.0], self.n)]
        warm=self.config['solver'].get('initial_state_by_finger',{}).get(self.finger)
        if seed==0 and warm is not None:
            warm=np.asarray(warm,float)
            if warm.shape!=x.shape:raise ValueError('Warm-start pose grid does not match configuration')
            x=np.clip(warm,lower+1e-8,upper-1e-8)
        self.initial_vector = x.copy()
        for stage, collide in (('hand_loop_fit', True), ('hand_clearance_fit', True)):
            fit = least_squares(lambda z: self.residual_hi(z, collide), x, bounds=(lower, upper), max_nfev=self.config['solver']['fit_evaluations'], ftol=1e-08, xtol=1e-08, gtol=1e-07, tr_solver='lsmr', x_scale='jac')
            x = fit.x
            p, _, _, dist, angle, _, clear = self.attributes(x)
            info = {'stage': stage, 'nfev': fit.nfev, 'closure_mm': float(abs(dist - self.HI).max()), 'loop_error_mm': float(abs(np.array(self.loop_error(p))).max()), 'clearance_mm': float(clear.min()), 'normal_deviation_deg': float(np.rad2deg(np.arcsin(np.clip(abs(angle).max(), 0, 1))))}
            self.history.append(info)
            print(json.dumps({'finger': self.finger, 'start': seed, **info}), flush=True)
        z = np.r_[x, min(0.99999, abs(self.attributes(x)[4]).max() + 1e-05)]

        def inequality(v):
            tangent = self.attributes(v[:-1])[4]
            return np.r_[self.constraints_hi(v[:-1]), v[-1] - tangent, v[-1] + tangent]
        result = minimize(lambda v: v[-1], z, method='SLSQP', bounds=list(zip(np.r_[lower, 0.0], np.r_[upper, 0.999999])), constraints=[{'type': 'eq', 'fun': lambda v: self.equality_hi(v[:-1])}, {'type': 'ineq', 'fun': inequality}], options={'maxiter': self.config['solver']['refinement_iterations'], 'ftol': 1e-09})
        refined = result.x[:-1]
        usable = abs(self.equality_hi(refined)).max() < 1e-05 and self.constraints_hi(refined).min() > -1e-05
        if usable:
            x = refined
        self.history.append({'stage': 'HI_minimax', 'success': bool(result.success), 'message': str(result.message), 'iterations': int(result.nit), 'usable': bool(usable)})
        report = self.validate_hi(x)[0]
        print(json.dumps({'finger': self.finger, 'start': seed, 'stage': 'dense', **report}), flush=True)
        return x


def validate_interface_configuration(config):
    if config.get('schema_version')!=1 or config.get('design')!='mechanism1':raise ValueError('Invalid Mecha1 HI configuration')
    if config['objective']['primary']!='minimize_maximum_HI_tangent_component':raise ValueError('Invalid HI objective')
    if config['fixed_parameters'].get('HI_mm')!=10.:raise ValueError('Mecha1 HI is fixed at 10 mm')
    if config['mounting']['A_hover_mm']!=10. or config['mounting']['AB_length_mm']!=20.:raise ValueError('This HI trial retains the shared 10 mm hover / 20 mm AB mount')
    if config['initial_condition']!={'hand_flexion_deg':[0.,0.,0.],'HI_alignment':'surface_normal','mechanism_articulation':'free'}:raise ValueError('HI synthesis requires straight hand, normal HI and free mechanism articulation')
    if config['fixed_parameters']['serial_spans']!='anatomical_lengths_with_offsets':raise ValueError('Mechanical spans must be distinguished from anatomy')
    if config['solver']['validation_samples']<1001 or config['solver']['collocation_samples']<5:raise ValueError('Insufficient HI validation samples')
    if config['acceptance']['minimum_hand_clearance_mm']<=0:raise ValueError('Positive hand clearance is required')
    for key in ('link_radius_mm','plate_edge_radius_mm','HI_radius_mm','I_contact_exclusion_mm'):
        if config['collision_model'][key]<=0:raise ValueError('Invalid finite-size collision dimensions')
    if config['collision_model']['I_contact_exclusion_mm']>=10:raise ValueError('HI contact exemption cannot hide the entire rod')


def interface_document(fit,x,version,validation=None):
    p=fit.attributes(x)[0]
    fit._validation_initial={n:p[0,j].copy() for j,n in enumerate(NAMES)}
    report=validation[0] if validation else None
    doc=fit.document(x[:9],version,report)
    headings=x[9:].reshape(-1,3)
    if validation:
        _,q,s,_,_,_,_=validation
    else:q=headings[:,0]-headings[0,0];s=fit.s
    doc['mechanism'].update(name=f'{version} Mecha1 {fit.finger} · dorsal HI',status='accepted_sampled_HI_attachment' if report and report['accepted'] else 'unvalidated_HI_initialization' if report is None else 'rejected_HI_candidate')
    doc['mechanism']['notes']=['AB fixed and shared across fingers; A is elevated above the MCP.',
        'The hand travels from straight to its specified curl limit; mechanical articulation may differ.',
        'HI is a fixed 10 mm rod, with revolute joints at H and I; I is the upper distal midpoint.',
        'HI starts surface-normal. Filled plate and finite-width hand interference are constrained.',
        'ADE q is a generalized input coordinate. Rear motor drive and input power are excluded.']
    for node in doc['nodes']:
        if node['id']=='h':node.update(kind='reference',external_joint_type='revolute',role='external revolute output port for HI connector')
    doc['finger_motion'].update(objective='minimize_maximum_HI_tangent_component',
        mechanical_initial_headings_deg=headings[0].tolist(),
        reference='full prescribed human travel; no mechanical joint-angle matching')
    doc['distal_interface']={'HI_length_mm':fit.HI,'H_joint':'revolute','I_joint':'revolute',
        'I_surface':'distal_phalanx_upper_dorsal','I_longitudinal_fraction':.5,
        'collision_model':copy.deepcopy(fit.collision),'human_widths_mm':copy.deepcopy(fit.anatomy['phalanx_widths_mm']),
        'palm':copy.deepcopy(fit.anatomy['palm']),'power_transmission':'excluded',
        'collision_scope':'Sampled sagittal hand/link interference. Core projected crossings require a layered assembly; lateral hardware, bearings and cross-finger 3D clearance are not certified.'}
    doc['optimization_provenance'].update(objective='minimize_maximum_HI_tangent_component',
        prescribed_input_schedule_deg=q.tolist(),passive_hand_progress_schedule=s.tolist(),
        terminal_input_deg=float(q[-1]),fixed_HI_length_mm=fit.HI,
        hand_motion_feasible=bool(report and report['accepted']),collision_free=bool(report and report['accepted']),
        minimum_signed_clearance_mm=report.get('minimum_hand_clearance_mm') if report else None,
        maximum_rod_closure_error_mm=report.get('maximum_HI_closure_error_mm') if report else None,
        maximum_perpendicular_deviation_deg=report.get('maximum_normal_deviation_deg') if report else None,
        accepted=bool(report and report['accepted']))
    doc['analysis']['workspace_sweep'].update(q_min_deg=0.,q_max_deg=float(q[-1]),steps=len(q))
    return doc


def run_interface_optimization(config,version,output=None,fingers=None,starts=None,iterations=None,resume=False):
    validate_interface_configuration(config)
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
            fit=FingerInterfaceOptimizer(finger,config);x=fit.solve_hi(seed);validation=fit.validate_hi(x)
            report=validation[0]
            trials.append({'start':seed,'validation':report,'solver_history':fit.history})
            violation=max(0.,-report['minimum_hand_clearance_mm'])+report['maximum_HI_closure_error_mm']+max(0.,-report['minimum_shape_constraint'])+int(not report['monotonic_input'])
            rank=(not report['accepted'],report['maximum_normal_deviation_deg'] if report['accepted'] else violation)
            if best is None or rank<best[0]:best=(rank,fit,x,validation)
        _,fit,x,validation=best;report=validation[0];folder=destination/finger
        result={'design':'mechanism1','finger':finger,'version':version,'objective':config['objective']['primary'],
            'status':'accepted_sampled_HI_attachment' if report['accepted'] else 'rejected_HI_candidate',
            'fixed_HI_mm':fit.HI,'validation':report,'trials':trials,'global_optimum_certified':False,
            'scope':'Prescribed full hand travel with fixed dorsal HI and finite-size planar hand clearance; no power transmission or physical 3D assembly certification.'}
        inputs={'availability':'frozen_input_snapshot','configuration':config,
            'reference_definition':file_record(ROOT/config['definition']),'anatomy':file_record(ROOT/config['hand_definition']),
            'optimizer_source':file_record(Path(__file__)),'core_geometry_source':file_record(ROOT/'src/co-optimization/human_finger_optimizer.py'),
            'kinematics_source':file_record(ROOT/'src/analysis/mechanism1.py'),'collision_source':file_record(ROOT/'src/analysis/finger_interface.py'),
            'geometry_coordinate_order':fit.coordinate_order,'pose_coordinate_order':['absolute_AD_clockwise_deg','absolute_DG_clockwise_deg','absolute_GH_clockwise_deg'],
            'initial_parameters':fit.initial_vector.tolist(),'optimized_parameters':x.tolist()}
        doc=interface_document(fit,x,version,validation)
        initial_doc=interface_document(fit,fit.initial_vector,version)
        write_outputs(folder,doc,result,inputs,initial_doc)
        write_yaml(folder/'input/anatomy.yaml',fit.anatomy);write_yaml(folder/'input/optimization.yaml',config)
        write_yaml(folder/'output/solver_history.yaml',fit.history)
        entries[finger]={'definition':f'{finger}/mechanism.yaml','input':f'{finger}/input','output':f'{finger}/output',
                         'analysis':'analysis','accepted':report['accepted']}
        if not report['accepted']:failed.append(finger)
        write_yaml(manifest_path,{'version':version,'design':'mechanism1','objective':config['objective']['primary'],
            'updated_at_utc':datetime.now(timezone.utc).isoformat(),'status':'accepted_sampled_HI_attachment' if all(e['accepted'] for e in entries.values()) else 'contains_rejected_candidates',
            'analysis':'analysis','motion':'analysis/motion.gif','candidates':entries})
    from finger_analysis import run_finger_version_analysis
    run_finger_version_analysis(destination,gif_frames=config['analysis']['gif_frames'])
    print(json.dumps({'output':str(destination),'accepted':[f for f in selected if f not in failed],'rejected':failed}),flush=True)
    return 2 if failed else 0
