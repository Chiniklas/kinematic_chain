"""Shared constrained optimizer for finger motion and rod-interface designs."""
from pathlib import Path
import sys, copy, json, time, argparse
from datetime import datetime, timezone
import numpy as np, yaml
from scipy.optimize import least_squares, minimize
from scipy.interpolate import PchipInterpolator
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'src'), str(ROOT / 'src/analysis')]
import collision_geometry
from types import SimpleNamespace
from candidate_io import write_outputs, write_yaml, file_record
from design_adapters import adapter_from_config
DEFAULT_CONFIG = Path(__file__).with_name('config') / 'mechanism2' / 'optimization.yaml'
CAPS = {'index': 0.845, 'middle': 1.0, 'ring': 1.0, 'little': 0.705}
NAMES = ['a', 'b', 'c', 'd', 'e', 'f', 'g', 'h']
IDX = {n: i for i, n in enumerate(NAMES)}
EDGES = [('a', 'b'), ('b', 'c'), ('c', 'd'), ('c', 'g'), ('d', 'g'), ('e', 'f'), ('f', 'g'), ('g', 'h'), ('f', 'h')]
LKEYS = ['L_ab', 'L_bc', 'L_cd', 'L_ad', 'L_ae', 'L_de', 'L_cg', 'L_dg', 'L_ef', 'L_fg', 'L_gh', 'L_fh']

def cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]

def circ(a, b, r1, r2, sign):
    delta = b - a
    dist = np.maximum(abs(delta), 1e-08)
    along = (r1 * r1 - r2 * r2 + dist * dist) / (2 * dist)
    square = r1 * r1 - along * along
    return (a + (along + 1j * sign * np.sqrt(np.maximum(square, 1e-10))) * delta / dist, square)

def point_seg(p, a, b):
    v = b - a
    frac = np.clip(np.sum((p - a) * v, axis=-1) / np.maximum(np.sum(v * v, axis=-1), 1e-12), 0, 1)
    return np.sqrt(np.sum((p - (a + frac[..., None] * v)) ** 2, axis=-1) + 1e-12)

class MechanismOptimizer:

    def __init__(self, finger, n=31, config=None):
        self.config = config or yaml.safe_load(DEFAULT_CONFIG.read_text())
        self.finger = finger
        self.module = collision_geometry
        self.cap = float(self.config['curl_limits'][finger])
        self.n = n
        self.adapter = adapter_from_config(ROOT, self.config)
        if self.adapter.name=='mechanism1':
            raise ValueError('Use the dedicated Mecha1 finger or HI synthesis engine')
        self.rod_length = self.adapter.rod_length_mm
        self.source = self.adapter.source_definition(ROOT, self.config, finger)
        hand = yaml.safe_load((ROOT / self.config['hand_definition']).read_text())
        mount = next((a for a in self.source['exoskeleton_attachments'] if a['id'] == 'dorsal_input_mount'))
        objective = {'objective': {'id': finger + '_finger_design', 'finger': finger}, 'phalanx_lengths_mm': hand['fingers'][finger]['phalanx_lengths_mm'], 'joint_flexion_ranges_deg': {k: {'min': 0.0, 'max': v} for k, v in hand['fingers'][finger]['joint_flexion_max_deg'].items()}}
        self.problem = SimpleNamespace(nominal_design=self.source, dorsal_clearance_mm=mount['dorsal_clearance_mm'], ad_tilt_deg=mount.get('ad_tilt_deg', 0.0), input_phase_deg=mount.get('input_phase_deg', 0.0), objectives=(SimpleNamespace(data=objective, finger=finger, id=finger + '_finger_design'),))
        self.initial_full_vector = None
        self.lengths0 = {r['id']: r['value'] for r in self.source['dimensions']}
        self.ad = self.lengths0['L_ad']
        self.tilt = np.deg2rad(self.problem.ad_tilt_deg)
        self.rot = np.exp(-1j * self.tilt)
        self.mount = self.problem.dorsal_clearance_mm
        obj = copy.deepcopy(self.problem.objectives[0].data)
        for v in obj['joint_flexion_ranges_deg'].values():
            v['max'] *= self.cap
        self.objective = SimpleNamespace(data=obj, finger=finger, id=finger + '_finger_design')
        self.problem.objectives = (self.objective,)
        self.s = np.linspace(0, 1, n)
        self.finger_lengths = np.array(list(obj['phalanx_lengths_mm'].values()), float)
        self.angles = np.deg2rad([v['max'] for v in obj['joint_flexion_ranges_deg'].values()])
        self.hand = self.hand_points(self.s)
        self.r4, self.tangent, self.normal = self.adapter.contact_geometry(self.hand, self.finger_lengths[-1], float(hand['phalanx_widths_mm']['distal']))
        h0 = self.r4[0] + self.rod_length * self.normal[0]
        self.h0 = complex(*h0) / self.rot
        pos = {r['id']: complex(*r['initial_position_mm']) for r in self.source['nodes']}
        first_length = self.lengths0['L_ab']
        self.x0 = np.array([first_length, pos['c'].real, pos['c'].imag, pos['e'].real, pos['e'].imag, pos['f'].real, pos['f'].imag, pos['g'].real, pos['g'].imag])
        self.bounds_len = {key: tuple(value) for key, value in self.config['link_bounds_mm'].items()}
        self.bounds_len['L_ae'] = (15.0, max(60.0, self.ad + 30.0))
        self.qend = float(self.source.get('optimization_provenance', {}).get('terminal_input_deg', 40)) * self.cap
        self.edge_pairs = [tuple(d['nodes']) for d in self.source['dimensions'] if d['body']!='ground']
        self.plate_nodes = [b['nodes'] for b in self.source['bodies'] if b['kind']!='ground' and len(b['nodes'])>=3]
        segments = len(self.edge_pairs)+1
        self.collision_group_sizes = [n*segments*9*4, n*segments*4] + [n*4*9]*len(self.plate_nodes)
        self.history = []
        self.calls = 0

    def hand_points(self, s):
        angles = -s[:, None] * np.cumsum(self.angles)
        dirs = np.stack([np.cos(angles), np.sin(angles)], -1)
        starts = np.tile([0.0, -self.mount], (len(s), 1))
        return np.concatenate([starts[:, None], starts[:, None] + np.cumsum(dirs * self.finger_lengths[None, :, None], axis=1)], axis=1)

    def geometry(self, x):
        """Close both loops on the chosen initial branch; H stays rigid on FGH."""
        ab = x[0]
        c0 = complex(x[1], x[2])
        e = complex(x[3], x[4])
        f0 = complex(x[5], x[6])
        g0 = complex(x[7], x[8])
        h0 = self.h0
        a = complex(-self.ad, 0)
        d = 0j
        lens = np.array([ab, abs(c0 - (a + ab * np.exp(1j * (np.pi / 2 - np.deg2rad(self.problem.input_phase_deg))))), abs(c0), self.ad, abs(e - a), abs(e), abs(g0 - c0), abs(g0), abs(f0 - e), abs(f0 - g0), abs(h0 - g0), abs(h0 - f0)])
        q = np.r_[0.0, x[9:]]
        b = a + ab * np.exp(1j * (np.pi / 2 - np.deg2rad(q + self.problem.input_phase_deg)))
        sign_c = np.sign(np.imag(np.conj(a + ab * np.exp(1j * (np.pi / 2 - np.deg2rad(self.problem.input_phase_deg)))) * c0)) or 1
        c, valid1 = circ(np.zeros(self.n, dtype=complex), b, lens[2], lens[1], sign_c)
        g = g0 * c / c0
        sign_f = np.sign(np.imag(np.conj(g0 - e) * (f0 - e))) or 1
        f, valid2 = circ(np.full(self.n, e), g, lens[8], lens[9], sign_f)
        h = g + (h0 - g0) * (f - g) / (f0 - g0)
        p = np.stack([np.full(self.n, a), b, c, np.zeros(self.n, dtype=complex), np.full(self.n, e), f, g, h], axis=1) * self.rot
        positions = np.stack([p.real, p.imag], axis=-1)
        return (positions, lens, np.r_[valid1, valid2])

    def collisions(self, p):
        """Conservative capsule/plate residuals with explicit mount/contact exemptions."""
        seg = []
        for first, last in self.edge_pairs:
            a = p[:, IDX[first]].copy()
            b = p[:, IDX[last]].copy()
            length = np.maximum(np.linalg.norm(b - a, axis=1), 1e-08)
            if first == self.adapter.mount_node:
                a += np.minimum(12 / length, 0.999)[:, None] * (b - a)
            if last == self.adapter.mount_node:
                b += np.minimum(12 / length, 0.999)[:, None] * (a - b)
            seg.append((a, b, 2.0))
        a = p[:, 7]
        b = self.r4.copy()
        length = np.maximum(np.linalg.norm(b - a, axis=1), 1e-08)
        b += np.minimum(4 / length, 0.999)[:, None] * (a - b)
        seg.append((a, b, 1.5))
        a = np.stack([r[0] for r in seg], axis=1)
        b = np.stack([r[1] for r in seg], axis=1)
        radii = np.array([r[2] for r in seg])
        segments = np.diff(self.hand, axis=1)
        heading = np.arctan2(segments[:, :, 1], segments[:, :, 0])
        normal = np.stack([-np.sin(heading), np.cos(heading)], -1)
        widths = np.array([20.0, 15.0, 10.0])
        off = -normal * widths[None, :, None] / 2
        palm_y = -self.mount - 12.5
        ha = np.concatenate([np.tile([-90.0, palm_y], (self.n, 1))[:, None], self.hand[:, :3] + off], axis=1)
        hb = np.concatenate([np.tile([0.0, palm_y], (self.n, 1))[:, None], self.hand[:, 1:] + off], axis=1)
        hr = np.array([12.5, 10, 7.5, 5])
        u = np.linspace(0, 1, 9)
        pts = a[:, :, None, :] + u[None, None, :, None] * (b - a)[:, :, None, :]
        distances = point_seg(pts[:, :, :, None, :], ha[:, None, None, :, :], hb[:, None, None, :, :]) - radii[None, :, None, None] - hr[None, None, None, :]
        aa = a[:, :, None, :]
        bb = b[:, :, None, :]
        cc = ha[:, None, :, :]
        dd = hb[:, None, :, :]
        dists = np.minimum.reduce([point_seg(aa, cc, dd), point_seg(bb, cc, dd), point_seg(cc, aa, bb), point_seg(dd, aa, bb)])
        intersects = (cross(bb - aa, cc - aa) * cross(bb - aa, dd - aa) <= 0) & (cross(dd - cc, aa - cc) * cross(dd - cc, bb - cc) <= 0)
        exact = np.where(intersects, 0, dists) - radii[None, :, None] - hr[None, None, :]
        residual = [np.maximum(1.0 - distances, 0).ravel(), np.maximum(1.0 - exact, 0).ravel()]
        for ids in self.plate_nodes:
            poly = p[:, [IDX[z] for z in ids]].copy()
            if self.adapter.mount_node in ids:
                at = ids.index(self.adapter.mount_node)
                d = poly[:, at]
                c = poly[:, at-1]
                g = poly[:, (at+1)%len(ids)]
                tc = d + np.minimum(12 / np.maximum(np.linalg.norm(c - d, axis=1), 1e-08), 0.999)[:, None] * (c - d)
                tg = d + np.minimum(12 / np.maximum(np.linalg.norm(g - d, axis=1), 1e-08), 0.999)[:, None] * (g - d)
                poly = np.stack([c, tc, tg, g], axis=1)
            points = ha[:, :, None] + u[None, None, :, None] * (hb - ha)[:, :, None]
            pa = poly[:, None, None, :, :]
            pb = np.roll(poly, -1, axis=1)[:, None, None, :, :]
            pp = points[:, :, :, None, :]
            distance = point_seg(pp, pa, pb).min(axis=-1)
            signs = cross(pb - pa, pp - pa)
            inside = np.all(signs >= 0, axis=-1) | np.all(signs <= 0, axis=-1)
            distance = np.where(inside, -distance, distance) - hr[None, :, None] - 2
            residual.append(np.maximum(1.0 - distance, 0).ravel())
        return np.concatenate(residual)

    def residual(self, x, collision=False, focus=None):
        self.calls += 1
        p, lens, valid = self.geometry(x)
        h = p[:, 7]
        delta = h - self.r4
        distance = np.maximum(np.linalg.norm(delta, axis=1), 1e-08)
        unit = delta / distance[:, None]
        angle = np.sum(unit * self.tangent, axis=1)
        weights = np.ones(self.n) if focus is None else focus
        residual = [20 * (distance - self.rod_length), 10 * angle * weights, 10 * np.maximum(0.05 - np.sum(unit * self.normal, axis=1), 0)]
        residual.append(np.maximum(-valid, 0) / 20)
        for i, key in enumerate(LKEYS):
            if key in self.bounds_len:
                lo, hi = self.bounds_len[key]
                residual.append(np.array([max(lo - lens[i], 0), max(lens[i] - hi, 0)]) * 100)
        q = np.r_[0.0, x[9:]]
        residual.append(3 * np.maximum(0.01 - np.diff(q), 0))
        residual.append((x[:9] - self.x0) * 0.0001)
        if collision:
            residual.append(self.collisions(p) * 3)
        return np.concatenate(residual)

    def solve(self, seed=0):
        rng = np.random.default_rng(seed)
        geometry = self.x0.copy()
        if seed and self.ad < 40:
            variants = self.config['short_mount_alternate_starts']
            geometry = np.array(variants[(seed - 1) % len(variants)], float)
            geometry += rng.normal(0, 0.025, 9) * np.maximum(abs(geometry), 5)
            self.qend = 45.0 * self.cap / 0.845
        elif seed:
            geometry += rng.normal(0, 0.07, 9) * np.maximum(abs(geometry), 5)
        initial = np.r_[geometry, np.linspace(0, self.qend, self.n)[1:]]
        lo = np.r_[self.config['solver']['coordinate_lower_bounds'], np.full(self.n - 1, 0.01)]
        hi = np.r_[self.config['solver']['coordinate_upper_bounds'], np.full(self.n - 1, self.config['solver']['maximum_input_deg'])]
        initial = np.clip(initial, lo + 0.001, hi - 0.001)
        self.initial_full_vector = initial.copy()
        start = time.time()
        for stage, collision, nfev in [('alignment', False, self.config['solver']['alignment_evaluations']), ('clearance', True, self.config['solver']['clearance_evaluations'])]:
            result = least_squares(lambda x: self.residual(x, collision), initial, bounds=(lo, hi), max_nfev=nfev, ftol=1e-08, xtol=1e-08, gtol=1e-07, x_scale='jac')
            initial = result.x
            p, lens, valid = self.geometry(initial)
            delta = p[:, 7] - self.r4
            dist = np.linalg.norm(delta, axis=1)
            angles = np.rad2deg(np.arcsin(np.clip(abs(np.sum(delta * self.tangent, axis=1)) / dist, 0, 1)))
            print(json.dumps(dict(finger=self.finger, seed=seed, stage=stage, nfev=result.nfev, seconds=round(time.time() - start, 1), max_angle_deg=float(angles.max()), max_rod_error_mm=float(abs(dist - self.rod_length).max()), min_internal_valid=float(valid.min()), collision_loss=float(np.linalg.norm(self.collisions(p))), q_end=float(initial[-1]))), flush=True)
            self.history.append(dict(stage=stage, nfev=result.nfev, cost=float(result.cost), max_angle_deg=float(angles.max()), max_rod_error_mm=float(abs(dist - self.rod_length).max())))
        return initial

def refine_minimax(fit, x):
    """Minimize the worst angle with equality closure and inequality constraints."""

    def attributes(z):
        p, lens, valid = fit.geometry(z[:-1])
        delta = p[:, 7] - fit.r4
        dist = np.linalg.norm(delta, axis=1)
        unit = delta / dist[:, None]
        angle = np.sum(unit * fit.tangent, axis=1)
        normal = np.sum(unit * fit.normal, axis=1)
        return (p, lens, valid, dist, angle, normal)
    p, lens, valid, dist, angle, normal = attributes(np.r_[x, 1.0])
    z0 = np.r_[x, min(0.9999, max(abs(angle)) + 0.0001)]

    def equality(z):
        return (attributes(z)[3][1:] - fit.rod_length) / fit.rod_length

    def inequality(z):
        p, lens, valid, dist, angle, normal = attributes(z)
        parts = []
        for i, key in enumerate(LKEYS):
            if key in fit.bounds_len:
                lo, hi = fit.bounds_len[key]
                parts.extend([(lens[i] - lo) / 20, (hi - lens[i]) / 20])
        collision = fit.collisions(p)
        n = fit.n
        groups = fit.collision_group_sizes
        at = 0
        worst = []
        for count in groups:
            worst.append(collision[at:at + count].reshape(n, -1).max(axis=1))
            at += count
        assert at == len(collision)
        clearance = 1 - np.max(worst, axis=0)
        return np.r_[parts, np.diff(np.r_[0, z[9:-1]]) / 20, valid / 100, (clearance - fit.config['solver']['collocation_clearance_mm']) / 10, z[-1] - angle, z[-1] + angle, normal - 0.05]
    lo = np.r_[fit.config['solver']['coordinate_lower_bounds'], np.full(fit.n - 1, 0.01), 0]
    hi = np.r_[fit.config['solver']['coordinate_upper_bounds'], np.full(fit.n - 1, fit.config['solver']['maximum_input_deg']), 0.99999]
    count = 0
    start = time.time()

    def callback(z):
        nonlocal count
        count += 1
        if count % 40 == 0:
            print(json.dumps(dict(finger=fit.finger, stage='minimax', iteration=count, angle=float(np.rad2deg(np.arcsin(min(1, z[-1])))), min_constraint=float(inequality(z).min()), seconds=round(time.time() - start, 1))), flush=True)
    res = minimize(lambda z: z[-1], z0, method='SLSQP', bounds=list(zip(lo, hi)), constraints=[{'type': 'eq', 'fun': equality}, {'type': 'ineq', 'fun': inequality}], callback=callback, options={'maxiter': fit.config['solver']['minimax_iterations'], 'ftol': 1e-09, 'disp': False})
    _, _, _, dist, angle, _ = attributes(res.x)
    meta = {'success': bool(res.success), 'message': str(res.message), 'iterations': int(res.nit), 'max_angle_deg': float(np.rad2deg(np.arcsin(min(1.0, abs(angle).max())))), 'minimum_constraint': float(inequality(res.x).min()), 'closure_error_mm': float(abs(dist - fit.rod_length).max())}
    print(json.dumps({'finger': fit.finger, 'stage': 'minimax_complete', **meta}), flush=True)
    fit.history.append({'stage': 'minimax', **meta})
    if max(abs(equality(res.x))) < 0.001 and inequality(res.x).min() > -0.01:
        return (res.x[:-1], meta)
    return (x, meta)

def validate_dense(fit, x):
    """Replay the selected branch and exact rod closure on a denser independent grid."""
    n = int(fit.config['solver']['validation_samples'])
    dense = type(fit)(fit.finger, n, fit.config)
    progress = dense.s
    q = PchipInterpolator(fit.s, np.r_[0.0, x[9:]])(progress)
    for _ in range(7):
        p, lens, valid = dense.geometry(np.r_[x[:9], q[1:]])
        error = np.linalg.norm(p[:, 7] - dense.r4, axis=1) - fit.rod_length
        plus = dense.geometry(np.r_[x[:9], q[1:] + 0.0001])[0][:, 7]
        minus = dense.geometry(np.r_[x[:9], q[1:] - 0.0001])[0][:, 7]
        derivative = (np.linalg.norm(plus - dense.r4, axis=1) - np.linalg.norm(minus - dense.r4, axis=1)) / 0.0002
        q[1:] -= np.clip(error[1:] / np.where(abs(derivative[1:]) > 1e-09, derivative[1:], 1e-09), -0.5, 0.5)
    p, lens, valid = dense.geometry(np.r_[x[:9], q[1:]])
    clearances = []
    for k in range(n):
        positions = {name: tuple(p[k, j]) for j, name in enumerate(NAMES)}
        caps = fit.module._hand_capsules(dense.problem, dense.objective, float(progress[k]))
        values = []
        for _, a, b in fit.module._mechanism_segments(dense.problem, positions, 12):
            values.extend((fit.module._segment_distance(a, b, c, d) - 2 - radius for _, c, d, radius in caps))
        for _, poly in fit.module._mechanism_polygons(dense.problem, positions, 12):
            values.extend((fit.module._segment_polygon_signed_distance(c, d, poly, 7) - 2 - radius for _, c, d, radius in caps))
        rod = fit.module._trim_segment_endpoint(positions['h'], tuple(dense.r4[k]), 4, False)
        if rod:
            values.extend((fit.module._segment_distance(*rod, c, d) - 1.5 - radius for _, c, d, radius in caps))
        clearances.append(min(values))
    delta = p[:, 7] - dense.r4
    distance = np.linalg.norm(delta, axis=1)
    angle = np.rad2deg(np.arcsin(np.clip(abs(np.sum(delta * dense.tangent, axis=1)) / distance, 0, 1)))
    bounds_violation = max([0.0] + [max(lo - lens[LKEYS.index(key)], lens[LKEYS.index(key)] - hi, 0) for key, (lo, hi) in fit.bounds_len.items()])
    normal_side = np.sum(delta * dense.normal, axis=1)
    report = {'samples': n, 'minimum_clearance_mm': float(min(clearances)), 'maximum_normal_deviation_deg': float(angle.max()), 'rms_normal_deviation_deg': float(np.sqrt(np.mean(angle ** 2))), 'maximum_rod_closure_error_mm': float(abs(distance - fit.rod_length).max()), 'initial_normal_deviation_deg': float(angle[0]), 'input_range_deg': [float(q[0]), float(q[-1])], 'monotonic_input': bool(np.all(np.diff(q) > 0)), 'minimum_circle_height_squared_mm2': float(valid.min()), 'maximum_link_bound_violation_mm': float(bounds_violation), 'intended_side': bool(np.all(normal_side > 0))}
    tol = fit.config.get('normal_tolerance_deg', fit.adapter.required_normal_tolerance_deg)
    report['normal_requirement_passed'] = tol is None or report['maximum_normal_deviation_deg'] <= tol
    report['accepted'] = bool(min(clearances) >= -1e-06 and abs(distance - fit.rod_length).max() < 1e-05 and np.all(np.diff(q) > 0) and (valid.min() > 0.001) and (bounds_violation < 0.0001) and np.all(normal_side > 0) and report['normal_requirement_passed'])
    print(json.dumps({'finger': fit.finger, 'stage': 'dense_validation', **report}), flush=True)
    return (report, q, progress, p, angle, np.asarray(clearances), dense)

def mechanism_document(fit, x, q, progress, report, version):
    from plot_combined_abstraction import apply_finger_objective
    doc = copy.deepcopy(fit.source)
    doc.pop('optimization_provenance', None)
    doc.pop('mass_model', None)
    for body in doc['bodies']:
        if set(body['nodes']) == {'f','g','h'}:
            for key in ('render_shape','render_corner_node','render_arm_nodes','render_flesh_scale'):
                body.pop(key, None)
    doc['mechanism'].update(id=f'{fit.adapter.name}_{fit.finger}_{version}', name=f'{version} {fit.adapter.name} — {fit.finger}', status='accepted_sampled_planar_candidate' if report.get('accepted') else 'rejected_hard_constraint_candidate' if 'accepted' in report else 'unvalidated_initialization')
    doc['mechanism']['notes'] = ['Independent per-finger optimization; initial straight finger and surface-normal rod.', 'Input phase, AD, mount tilt and dorsal clearance retained from the reference mount.', 'Recorded normalized task progress is 0–1; anatomical curl equals task progress times curl_limit.', 'Planar sampled geometry only; no calibrated contact-force or full-hand 3D validation.']
    doc['human_hand_model']['nominal_flexion_deg'] = {'mcp': 0.0, 'pip': 0.0, 'dip': 0.0}
    doc = apply_finger_objective(doc, fit.objective.data)
    doc['finger_analysis_targets'] = [copy.deepcopy(fit.objective.data)]
    initial_fit = MechanismOptimizer(fit.finger, len(q), fit.config)
    points, lens, _ = initial_fit.geometry(np.r_[x[:9], q[1:]])
    for node in doc['nodes']:
        point = points[0, IDX[node['id']]]
        node['initial_position_mm'] = point.tolist()
        node['layout'] = (point / 14).tolist()
    for dimension in doc['dimensions']:
        dimension['value'] = float(lens[LKEYS.index(dimension['id'])])
        dimension['value_source'] = 'fixed_mount' if dimension['id'] == fit.adapter.fixed_dimension else 'constrained_optimization'
        dimension['optimizable'] = dimension['id'] != fit.adapter.fixed_dimension
    rod = next((a for a in doc['exoskeleton_attachments'] if a['id'] == 'distal_output_rod'))
    rod.update(mechanism_interface=fit.adapter.joint_at_H, hand_interface='revolute', assumed_length_mm=fit.rod_length, optimizable=False, value_source='fixed_design_requirement', surface='distal_phalanx_upper_dorsal' if fit.adapter.surface == 'dorsal' else 'distal_phalanx_lower_palmar', longitudinal_fraction=0.5, notes=['Fixed-length connector; length is never an optimization variable.', f'H joint: {fit.adapter.joint_at_H}; R4 joint: {fit.adapter.joint_at_R4}.'])
    if fit.adapter.surface == 'palmar':
        site = next((j for j in doc['human_hand_model']['joints'] if j['id'] == 'hand_distal_contact'))
        site['position_mm'][1] -= 10.0
    provenance = {'version': version, 'optimizer': 'scipy least_squares + SLSQP constrained minimax', 'design_adapter': fit.adapter.name, 'parent_definition': str(ROOT / fit.config['seed_directory'] / fit.finger / 'mechanism.yaml'), 'fixed_rod_length_mm': fit.rod_length, 'curl_limit': fit.cap, 'collision_free': report.get('minimum_clearance_mm', -1) >= 0, 'minimum_signed_clearance_mm': report.get('minimum_clearance_mm'), 'rod_closure_feasible': report.get('maximum_rod_closure_error_mm', 1) < 1e-05, 'maximum_rod_closure_error_mm': report.get('maximum_rod_closure_error_mm'), 'rod_closure_tolerance_mm': 1e-05, 'hand_motion_feasible': report.get('monotonic_input', False), 'prescribed_input_schedule_deg': q.tolist(), 'passive_hand_progress_schedule': progress.tolist(), 'anatomical_curl_schedule': (progress * fit.cap).tolist(), 'terminal_input_deg': float(q[-1]), 'collision_evaluation_poses': len(q), 'intended_workspace_mapping': 'exact_rod_closure_monotone_branch', 'maximum_perpendicular_deviation_deg': report.get('maximum_normal_deviation_deg'), 'promoted_to_nominal': False}
    doc['optimization_provenance'] = provenance
    doc['analysis'] = {'workspace_sweep': {'q_min_deg': 0.0, 'q_max_deg': float(q[-1]), 'steps': 181, 'solver_tolerance_mm': 1e-09, 'max_iterations': 200}}
    return doc

def export_record(folder, fit, x, validation, trials, version):
    report, q, progress, points, angle, clearances, dense = validation
    doc = mechanism_document(fit, x, q, progress, report, version)
    initial = fit.initial_full_vector
    seed_doc = mechanism_document(fit, initial, np.r_[0.0, initial[9:]], fit.s, {}, version)
    result = {'status': 'accepted_sampled_planar' if report['accepted'] else 'rejected_hard_constraint_candidate', 'finger': fit.finger, 'version': version, 'design': fit.adapter.name, 'fixed_HR4_mm': fit.rod_length, 'curl_limit': fit.cap, 'validation': report, 'trials': trials, 'global_optimum_certified': False, 'scope': 'Independent planar geometry; normalized ideal force gain, without calibrated actuator/contact mechanics.'}
    inputs = {'availability': 'frozen_input_snapshot', 'configuration': fit.config, 'optimizer_source': file_record(Path(__file__)), 'adapter_source': file_record(Path(__file__).with_name('design_adapters.py')), 'kinematics_source': file_record(Path(__file__)), 'reference_definition': file_record(ROOT / fit.config['seed_directory'] / fit.finger / 'mechanism.yaml'), 'anatomy': file_record(ROOT / fit.config['hand_definition']), 'initial_coordinate_parameters': initial[:9].tolist(), 'coordinate_order': ['AB', 'Cx', 'Cy', 'Ex', 'Ey', 'Fx', 'Fy', 'Gx', 'Gy'], 'fixed_mount': {'fixed_dimension': fit.adapter.fixed_dimension, 'fixed_length_mm': fit.lengths0[fit.adapter.fixed_dimension], 'tilt_deg': fit.problem.ad_tilt_deg, 'phase_deg': fit.problem.input_phase_deg, 'dorsal_clearance_mm': fit.mount}}
    inputs['fixed_mount'][fit.adapter.fixed_dimension[2:].upper()+'_mm'] = fit.lengths0[fit.adapter.fixed_dimension]
    if (folder / 'analysis').exists():
        import shutil
        shutil.rmtree(folder / 'analysis')
    write_outputs(folder, doc, result, inputs, seed_doc)
    write_yaml(folder / 'input/optimization.yaml', fit.config)
    write_yaml(folder / 'input/anatomy.yaml', yaml.safe_load((ROOT / fit.config['hand_definition']).read_text()))
    write_yaml(folder / 'output/solver_history.yaml', fit.history)
    return result


def validate_configuration(config):
    """Reject configurations the supplied adapters cannot faithfully implement."""
    if config.get('schema_version') != 1:
        raise ValueError('Unsupported optimization configuration version')
    adapter_from_config(ROOT, config)
    if config['design']=='mechanism1':
        if config['objective']['primary']=='minimize_side_mount_size':
            from side_mount_optimizer import validate_side_configuration
            return validate_side_configuration(config)
        if config['objective']['primary']=='minimize_maximum_HI_tangent_component':
            from finger_interface_optimizer import validate_interface_configuration
            return validate_interface_configuration(config)
        from human_finger_optimizer import validate_finger_configuration
        return validate_finger_configuration(config)
    expected = {'finger_flexion_deg': [0.0, 0.0, 0.0], 'spread_deg': 0.0, 'rod_alignment': 'surface_normal', 'motor_relative_angle_deg': 0.0}
    if config.get('initial_condition') != expected:
        raise ValueError('The current engine supports a straight, zero-spread, surface-normal initialization')
    if config['objective'] != {'primary': 'minimize_maximum_rod_tangent_component', 'rod_length_is_variable': False}:
        raise ValueError('Unsupported objective; rod length must be fixed')
    if set(config['curl_limits']) != set(CAPS) or any((not 0 < float(v) <= 1 for v in config['curl_limits'].values())):
        raise ValueError('Every finger needs a curl limit in (0,1]')
    solver = config['solver']
    if solver['collocation_samples'] < 3 or solver['validation_samples'] < solver['collocation_samples']:
        raise ValueError('Validation must be at least as dense as a collocation grid with at least three samples')
    if solver['starts'] < 1 or solver['collocation_clearance_mm'] < 0:
        raise ValueError('Invalid start count or clearance')
    if len(solver['coordinate_lower_bounds']) != 9 or len(solver['coordinate_upper_bounds']) != 9:
        raise ValueError('Nine initial-coordinate bounds are required')
    if any((a >= b for a, b in zip(solver['coordinate_lower_bounds'], solver['coordinate_upper_bounds']))):
        raise ValueError('Coordinate lower bounds must be below upper bounds')

def main():
    parser = argparse.ArgumentParser(description='Shared planar optimization: human finger motion or fixed rod interface.')
    parser.add_argument('--design', choices=['mechanism1', 'mechanism2', 'mechanism3', 'mecha1', 'mecha2', 'mecha3'], default='mechanism2')
    parser.add_argument('--config', type=Path)
    parser.add_argument('--finger', action='append', choices=list(CAPS))
    parser.add_argument('--version')
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--starts', type=int)
    parser.add_argument('--iterations', type=int)
    parser.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    design = {'mecha1': 'mechanism1', 'mecha2': 'mechanism2', 'mecha3': 'mechanism3'}.get(args.design, args.design)
    args.version = args.version or ('V8' if design == 'mechanism2' else 'V1')
    config_path = args.config or Path(__file__).with_name('config') / design / 'optimization.yaml'
    config = yaml.safe_load(config_path.read_text())
    if config['design'] != design:
        parser.error('Selected design and configuration adapter disagree')
    if design == 'mechanism2' and args.version == 'V9':
        from anatomical_tip import run
        if args.starts not in (None, 1):
            parser.error('Anatomical V9 synthesis has one deterministic start per finger')
        if args.iterations is not None and args.iterations < 1:
            parser.error('--iterations must be positive')
        destination = args.output_dir or ROOT/'designs/mechanism_2/candidates/V9'
        for finger in args.finger or CAPS:
            if (destination/finger/'mechanism.yaml').exists() and not args.resume:
                parser.error(f'{destination/finger} already exists; use --resume to rerun this version')
        return run(config, destination, args.finger, args.iterations)
    validate_configuration(config)
    if args.starts is not None and args.starts < 1:
        parser.error('--starts must be positive')
    if args.iterations is not None and args.iterations < 1:
        parser.error('--iterations must be positive')
    if design=='mechanism1':
        if config['objective']['primary']=='minimize_side_mount_size':
            from side_mount_optimizer import run_side_optimization
            return run_side_optimization(config,args.version,args.output_dir,args.finger,args.starts,args.iterations,args.resume)
        if config['objective']['primary']=='minimize_maximum_HI_tangent_component':
            from finger_interface_optimizer import run_interface_optimization
            return run_interface_optimization(config,args.version,args.output_dir,args.finger,args.starts,args.iterations,args.resume)
        from human_finger_optimizer import run_finger_optimization
        return run_finger_optimization(config,args.version,args.output_dir,args.finger,args.starts,args.iterations,args.resume)
    if args.iterations:
        config['solver']['alignment_evaluations'] = args.iterations
        config['solver']['clearance_evaluations'] = args.iterations
        config['solver']['minimax_iterations'] = args.iterations
    starts = args.starts or config['solver']['starts']
    fingers = args.finger or list(CAPS)
    destination = args.output_dir or ROOT / 'designs' / {'mechanism1':'mechanism_1','mechanism2':'mechanism_2','mechanism3':'mechanism_3'}[design] / 'candidates' / args.version
    destination.mkdir(parents=True, exist_ok=True)
    manifest_path = destination / 'manifest.yaml'
    existing_manifest = yaml.safe_load(manifest_path.read_text()) if manifest_path.exists() else {}
    entries = existing_manifest.get('candidates', {})
    for entry in entries.values():
        entry['analysis']='analysis'
    results = {}
    failed = []
    for finger in fingers:
        folder = destination / finger
        if (folder / 'mechanism.yaml').exists() and (not args.resume):
            parser.error(f'{folder} already exists; use --resume to rerun this version')
        best = None
        trials = []
        for seed in range(starts):
            fit = MechanismOptimizer(finger, int(config['solver']['collocation_samples']), config)
            x = fit.solve(seed)
            x, solver_status = refine_minimax(fit, x)
            validation = validate_dense(fit, x)
            report = validation[0]
            trials.append({'start': seed, 'minimax': solver_status, 'validation': report})
            violation = max(0, -report['minimum_clearance_mm']) + report['maximum_rod_closure_error_mm'] + report['maximum_link_bound_violation_mm']
            rank = (not report['accepted'], report['maximum_normal_deviation_deg'] if report['accepted'] else violation, report['maximum_normal_deviation_deg'])
            if best is None or rank < best[0]:
                best = (rank, fit, x, validation)
        _, fit, x, validation = best
        results[finger] = export_record(folder, fit, x, validation, trials, args.version)
        if not validation[0]['accepted']:
            failed.append(finger)
        entries[finger] = {'definition': f'{finger}/mechanism.yaml', 'input': f'{finger}/input', 'output': f'{finger}/output', 'analysis': 'analysis', 'accepted': validation[0]['accepted']}
        write_yaml(destination / 'manifest.yaml', {'version': args.version, 'updated_at_utc': datetime.now(timezone.utc).isoformat(), 'design': design, 'title': 'Fixed-interface four-finger minimax optimization', 'status': 'accepted_sampled_planar' if all((e['accepted'] for e in entries.values())) else 'contains_rejected_candidates', 'configuration': str(config_path), 'analysis': 'analysis', 'motion': 'analysis/motion.gif', 'candidates': entries})
    from version_analysis import run_version_analysis
    settings=config.get('analysis',{})
    run_version_analysis(destination,gif_frames=settings.get('gif_frames',32),gif_fps=settings.get('gif_fps',8))
    print(json.dumps({'output': str(destination), 'accepted': [f for f in results if f not in failed], 'rejected': failed}), flush=True)
    return 2 if failed else 0
if __name__ == '__main__':
    raise SystemExit(main())
