"""Synthesize the fixed-mount V9 six-bar for a compatible planar anatomical motion."""
import argparse
import csv
import shutil
from tempfile import TemporaryDirectory
from pathlib import Path

import numpy as np
import yaml
from scipy.optimize import least_squares, minimize

from inspire_tip import NORMAL_DEG, ROBOT, VERSIONS, Synthesis, robot_tip
from optimizer import (DEFAULT_CONFIG, LKEYS, ROOT, MechanismOptimizer, file_record,
                       mechanism_document, validate_dense, write_outputs, write_yaml)
from collision_geometry import joint_flexion_rad

JOINTS = ('mcp','pip','dip')
# Active flexion and MCP extension means from table 2 of PMID 39345665.
# Last value is the reference DIP/PIP slope in PMID 21452110.
ANATOMY = {
    'index': ([86.,97.2,81.6],25.7,.77),
    'middle': ([86.6,96.2,84.5],24.7,.75),
    'ring': ([84.2,96.,82.1],22.3,.75),
    'little': ([85.,91.8,84.6],26.3,.57),
}
KNOTS = np.linspace(0.,1.,1001)
VERSION = VERSIONS/'V9'


class AnatomicalFit(MechanismOptimizer):
    def hand_points(self, progress):
        schedule = self.config['posture']
        self.objective.data['joint_flexion_schedule_deg'] = schedule
        caps, extension, _ = ANATOMY[self.finger]
        self.objective.data['joint_flexion_ranges_deg'] = {
            k: {'min': -extension if k=='mcp' else 0., 'max': cap} for k,cap in zip(JOINTS,caps)}
        angles = np.column_stack(joint_flexion_rad(self.objective.data, progress))
        headings = -np.cumsum(angles, axis=1)
        links = self.finger_lengths[None,:,None]*np.stack((np.cos(headings),np.sin(headings)),axis=-1)
        base = np.broadcast_to([0.,-self.mount],(len(progress),1,2))
        return np.concatenate((base,base+np.cumsum(links,axis=1)),axis=1)


def select_posture(finger, lengths, base, target, seed_h):
    """Choose one compatible inverse solution, fitting the sharing of IP flexion."""
    caps, extension, slope = ANATOMY[finger]
    target = target[:,0] + 1j*target[:,1]
    s = KNOTS
    def geometry(controls):
        k = (1-s)**2*controls[0] + 2*s*(1-s)*controls[1] + s**2*controls[2]
        low, high = np.zeros(len(s)), np.full(len(s),110.)
        for _ in range(44):
            mid = (low+high)/2
            radius = abs(lengths[0]+lengths[1]*np.exp(-1j*np.deg2rad(mid))+
                         lengths[2]*np.exp(-1j*np.deg2rad((1+k)*mid)))
            outer = radius > abs(target-base)
            low = np.where(outer,mid,low)
            high = np.where(outer,high,mid)
        pip = (high+low)/2
        pip[0] = 0.
        dip = k*pip
        offset = lengths[0]+lengths[1]*np.exp(-1j*np.deg2rad(pip))+lengths[2]*np.exp(-1j*np.deg2rad(pip+dip))
        mcp = np.rad2deg(np.angle(offset/(target-base)))
        tip = base + np.exp(-1j*np.deg2rad(mcp))*offset
        distal = np.exp(-1j*np.deg2rad(mcp+pip+dip))
        return np.array([mcp,pip,dip]), tip, tip+(10j-lengths[2]/2)*distal

    def margins(x):
        a,_,_ = geometry(x)
        return np.r_[a[:,1:].min(axis=1)+[extension,0.,0.],caps-a.max(axis=1),
                     15.-max(abs(a[2]-slope*a[1])),np.min(np.diff(a[1:],axis=1),axis=1)]
    sol = minimize(lambda x: np.mean(abs(geometry(x)[2]-seed_h)**2), [.65,.7,.75],method='SLSQP',
                   bounds=[(.15,1.3)]*3,constraints={'type':'ineq','fun':margins},
                   options={'ftol':1e-8,'maxiter':100})
    angles, tip, _ = geometry(sol.x)
    if np.min(margins(sol.x)) < -1e-6 or np.max(abs(tip-target)) > 1e-7:
        raise ValueError(f'{finger}: no feasible inverse posture for the registered target')
    return angles.T, sol


def as_schedule(angles):
    return {key: a.tolist() for key,a in zip(JOINTS, angles.T)}


def smooth_start(angles):
    result = angles.copy()
    # Join the inverse solution at 1% with matching value and centered slope.
    k = 10
    u = np.arange(k)[:,None]/k
    delta = angles[k]-angles[0]
    slope = k*(angles[k+1]-angles[k-1])/2
    result[:k] = angles[0]+(2*delta-slope)*u+(slope-delta)*u**2
    return result


def synthesize(fit, coords, motor, iterations):
    cfg = fit.config['solver']
    target_h = fit.r4+fit.rod_length*fit.normal
    lo = np.r_[cfg['coordinate_lower_bounds'],np.full(fit.n-1,.0001)]
    hi = np.r_[cfg['coordinate_upper_bounds'],np.full(fit.n-1,cfg['maximum_input_deg'])]
    def residual(x):
        points,lengths,circles = fit.geometry(x)
        selected = np.array([lengths[LKEYS.index(k)] for k in fit.bounds_len])
        lower,upper = np.array(list(fit.bounds_len.values())).T
        return np.r_[(points[:,7]-target_h).ravel(),5*np.maximum(np.maximum(lower-selected,selected-upper),0),
                     .1*np.maximum(-circles,0),.035*(x[:9]-coords),
                     2*np.minimum(np.diff(np.r_[0.,x[9:]])-.001,0)]
    initial = np.r_[coords,motor[1:]]
    warm = least_squares(residual,np.clip(initial,lo,hi),bounds=(lo,hi),max_nfev=220)
    model = Synthesis(fit,coords,motor)
    z = warm.x-initial
    first = 1+2*len(fit.bounds_len)
    eq = np.arange(first+1,first+fit.n)
    inequality = np.r_[np.arange(1,first),np.arange(first+fit.n,len(model.values(z)))]
    constraints = [dict(type=kind,fun=lambda z,i=i:model.evaluate(z)[i],jac=lambda z,i=i:model.derivative(z)[i])
                   for kind,i in [('eq',eq),('ineq',inequality)]]
    sol = minimize(lambda z:model.evaluate(z)[0],z,jac=lambda z:model.derivative(z)[0],
                   bounds=list(zip(lo-initial,hi-initial)),constraints=constraints,method='SLSQP',
                   options={'maxiter':iterations,'ftol':1e-7})
    return initial+sol.x,sol


def optimize_finger(finger, folder, base_config, seed_root, iterations):
    source_dir = seed_root/finger/'input'
    config = dict(base_config,seed_directory=str(seed_root),seed_filename='input/mechanism.yaml',
                  normal_tolerance_deg=NORMAL_DEG,posture=as_schedule(np.zeros((2,3))))
    config['solver'] = dict(config['solver'],validation_samples=10001)
    fit = AnatomicalFit(finger,41,config)
    seed_doc = fit.source
    seed_motion = np.loadtxt(source_dir/'seed_motion.csv',delimiter=',',skiprows=1)
    if len(seed_motion)!=len(KNOTS) or not np.allclose(seed_motion[:,0],KNOTS):
        raise ValueError('Frozen seed H motion must have 1001 uniform phase knots')
    coverage = seed_doc['optimization_provenance']['robot_input_fraction_at_closure']
    reach = sum(fit.finger_lengths)
    base = fit.hand[0,0]
    target = robot_tip(finger,reach,KNOTS*coverage)+base
    angles,ik = select_posture(finger,fit.finger_lengths,complex(*base),target,seed_motion[:,1]+1j*seed_motion[:,2])
    config['posture'] = as_schedule(angles)
    fit = AnatomicalFit(finger,41,config)
    local = {r['id']:complex(*r['initial_position_mm'])/fit.rot for r in seed_doc['nodes']}
    coords = np.array([fit.lengths0['L_ab'],*[a for k in 'cefg' for a in (local[k].real,local[k].imag)]])
    pv = seed_doc['optimization_provenance']
    motor = np.interp(fit.s,pv['passive_hand_progress_schedule'],pv['prescribed_input_schedule_deg'])
    x,solver = synthesize(fit,coords,motor,iterations)
    config['posture'] = as_schedule(smooth_start(angles))
    fit = AnatomicalFit(finger,41,config)
    report,q,phase,points,deviation,clearance,dense = validate_dense(fit,x)
    caps,extension,slope = ANATOMY[finger]
    path = np.column_stack([config['posture'][k] for k in JOINTS])
    posture_ok = bool(np.all(path >= [-extension-1e-7,-1e-7,-1e-7]) and
                      np.all(path <= np.array(caps)+1e-7) and np.max(abs(path[:,2]-slope*path[:,1]))<=15.000001)
    actual_target = robot_tip(finger,reach,phase*coverage)+base
    error = np.linalg.norm(dense.hand[:,-1]-actual_target,axis=1)
    report.update(anatomical_bounds_and_band_passed=posture_ok,minimum_motor_step_deg=float(np.diff(q).min()),
                  max_tip_error_mm=float(max(error)),mean_tip_error_mm=float(error.mean()),
                  rms_tip_error_mm=float(np.mean(error**2)**.5))
    report['accepted'] = bool(report['accepted'] and posture_ok and q[-1]<=config['solver']['maximum_input_deg']
                              and report['max_tip_error_mm']<.02)
    if not report['accepted']:
        raise RuntimeError(f'{finger} failed dense acceptance: {report}')
    stride = 10
    # Export an independent 1001-pose mechanism replay; validation retains the finer grid.
    doc = mechanism_document(fit,x,q[::stride],KNOTS,report,'V9')
    doc['robot_tip_reference'] = {'progress':KNOTS.tolist(),'xy_mm':target.tolist()}
    doc['mechanism']['notes'][2] = 'Nominal joint angles use the sampled anatomical hand schedule. Task phase is normalized robot input.'
    doc['optimization_provenance'].update(optimizer='anatomical inverse posture and constrained six-bar synthesis',
               parent_definition='input/mechanism.yaml',robot_input_fraction_at_closure=coverage,
               dense_validation_samples=len(q),intended_workspace_mapping='compatible_anatomical_posture')
    for key in ('anatomical_curl_schedule','curl_limit'):
        doc['optimization_provenance'].pop(key,None)
    input_folder = folder/finger/'input'
    input_folder.mkdir(parents=True,exist_ok=True)
    seed_csv = input_folder/'seed_motion.csv'
    if seed_csv.resolve()!=(source_dir/'seed_motion.csv').resolve():
        shutil.copyfile(source_dir/'seed_motion.csv',seed_csv)
    sources = {}
    for key,p in [('robot',ROBOT),('anatomy',ROOT/config['hand_definition']),('optimizer',Path(__file__)),
                  ('synthesis',Path(__file__).with_name('inspire_tip.py'))]:
        sources[key] = dict(file_record(p),path=str(p.relative_to(ROOT)))
    inputs = dict(parent='input/mechanism.yaml',seed_H='input/seed_motion.csv',sources=sources,
                  bounds_deg=dict(flexion=caps,mcp_extension=extension),coupling_slope_reference=slope,
                  coupling_band_deg=15.,robot_input_fraction=coverage,validation_samples=len(q),
                  collocation_samples=fit.n,synthesis_iterations_limit=iterations)
    write_yaml(input_folder/'optimization.yaml',dict(base_config,seed_directory=str(VERSION.relative_to(ROOT)),seed_filename='input/mechanism.yaml',
               objective={'primary':'anatomical_robot_tip_tracking'},normal_tolerance_deg=NORMAL_DEG,
               seed_description='Frozen preliminary V9 mechanism and its H motion in the input directory',
               solver=dict(config['solver'],collocation_samples=fit.n,synthesis_iterations_limit=iterations)))
    result = dict(status='accepted_sampled_planar',finger=finger,version='V9',design='mechanism2',validation=report,
                  posture_sharing_controls=ik.x.tolist(),inverse_solver=str(ik.message),
                  synthesis_solver=str(solver.message),synthesis_iterations=int(solver.nit),
                  coordinate_order=['AB','Cx','Cy','Ex','Ey','Fx','Fy','Gx','Gy'],coordinates_mm=x[:9].tolist())
    write_outputs(folder/finger,doc,result,inputs,seed_doc)
    output = folder/finger/'output'
    np.savetxt(output/'dense_validation.csv',np.column_stack((phase,q,error,deviation,clearance)),delimiter=',',fmt='%.12g',
               header='phase,motor_deg,tip_error_mm,normal_deviation_deg,clearance_mm',comments='')
    with (VERSIONS/'V8/analysis/workspace.csv').open() as stream:
        baseline=np.array([[float(r['Tip_x_mm']),float(r['Tip_y_mm'])] for r in csv.DictReader(stream) if r['finger']==finger])
    full=robot_tip(finger,reach,KNOTS)+base
    table=np.column_stack((KNOTS,target,baseline,dense.hand[::stride,-1],full,path))
    np.savetxt(output/'trajectory.csv',table,delimiter=',',fmt='%.14g',
               header='progress,target_x,target_y,v8_x,v8_y,v9_x,v9_y,full_robot_x,full_robot_y,mcp_deg,pip_deg,dip_deg',comments='')
    print(f'{finger}: accepted; max nominal tip error {max(error):.6f} mm',flush=True)


def run(config, destination=None, fingers=None, iterations=None, seed_root=VERSION):
    from version_analysis import run_version_analysis
    destination = Path(destination or VERSION).resolve()
    destination.parent.mkdir(parents=True,exist_ok=True)
    # Complete synthesis and replay before updating the selected version on disk.
    with TemporaryDirectory(prefix='.mecha2-v9-',dir=destination.parent) as temp:
        staged = Path(temp)/'candidate'
        if destination.exists():
            shutil.copytree(destination,staged)
        for finger in (fingers or ANATOMY):
            optimize_finger(finger,staged,config,Path(seed_root).resolve(),iterations or 160)
        entries = {}
        for finger in ANATOMY:
            result = staged/finger/'output/result.yaml'
            if result.exists() and 'anatomical_bounds_and_band_passed' in yaml.safe_load(result.read_text())['validation']:
                entries[finger] = dict(definition=f'{finger}/mechanism.yaml',input=f'{finger}/input',output=f'{finger}/output',
                                       analysis='analysis',accepted=True)
        write_yaml(staged/'manifest.yaml',dict(version='V9',design='mechanism2',objective='anatomical_robot_tip_tracking',
                   candidates=entries,analysis='analysis',motion='analysis/motion.gif'))
        run_version_analysis(staged)
        backup = Path(temp)/'previous'
        if destination.exists():
            destination.rename(backup)
        try:
            staged.rename(destination)
        except OSError:
            if backup.exists():
                backup.rename(destination)
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--finger',action='append',choices=ANATOMY)
    parser.add_argument('--output',type=Path,default=VERSION)
    parser.add_argument('--seed-root',type=Path,default=VERSION)
    args=parser.parse_args()
    run(yaml.safe_load(DEFAULT_CONFIG.read_text()),args.output,args.finger,seed_root=args.seed_root)


if __name__=='__main__':
    main()
