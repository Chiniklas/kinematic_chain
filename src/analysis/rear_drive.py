"""Exact planar motor-crank/pushrod loop attached to Mecha1's rigid ADE body.

M is fixed behind AB, MN is the motor crank, NP is a constant-length pushrod,
and AP is a rigid rearward extension of ADE. Existing A-H geometry is unchanged.
The motor coordinate is inverted only on a verified monotonic assembly branch.
"""
from pathlib import Path
import numpy as np
import yaml
from mechanism1 import _circle

DEFAULT_CONFIG=Path(__file__).resolve().parents[2]/'designs/mechanism_1/rear_drive.yaml'


def load_settings():
    return yaml.safe_load(DEFAULT_CONFIG.read_text())


def _cross(a,b):
    return a.real*b.imag-a.imag*b.real


def rear_drive_for(document,q,points,settings=None):
    if document.get('side_mount_attachment') or document.get('distal_interface') or not document.get('mounting') or not document.get('finger_motion'):return None
    settings=load_settings() if settings is None else settings
    if not settings.get('enabled',False):return None
    finger=document['finger_motion']['finger'];group=settings['finger_groups'][finger]
    dims=settings['groups'][group]
    a=complex(*points[0,0]);m=a+complex(-float(dims['motor_rear_offset_mm']),float(settings['motor_height_relative_to_A_mm']))
    radius=float(settings['crank_length_mm']);length=float(dims['pushrod_length_mm'])
    local=complex(*settings['ADE_drive_pin_local_mm'])
    if radius<=0 or length<=0 or abs(local)<=0 or m.real>=a.real:raise ValueError('Invalid rear-drive dimensions')
    # AP stays rigid with ADE; use its actual orientation, not a separately animated tab.
    ad=points[:,3,0]-points[:,0,0]+1j*(points[:,3,1]-points[:,0,1])
    p=a+local*ad/abs(ad)
    n,margin=_circle(np.full(len(q),m),p,radius,length,int(settings['crank_assembly_branch']))
    if margin.min()<=1e-8:raise ValueError(f'{finger}: rear drive cannot close over the selected curl')
    motor_absolute=np.rad2deg(np.unwrap(np.angle(n-m)))
    motor=motor_absolute-motor_absolute[0]
    output_sine=np.abs(_cross((p-a)/abs(p-a),(p-n)/abs(p-n)))
    crank_sine=np.abs(_cross((n-m)/abs(n-m),(p-n)/abs(p-n)))
    if np.diff(motor).min()<=0 or output_sine.min()<=1e-6 or crank_sine.min()<=1e-6:
        raise ValueError(f'{finger}: rear-drive branch reverses or reaches a toggle')
    values=np.stack([np.full(len(q),m),n,p],axis=1)
    xy=np.stack([values.real,values.imag],axis=-1)
    error=max(float(abs(abs(n-m)-radius).max()),float(abs(abs(p-n)-length).max()),float(abs(abs(p-a)-abs(local)).max()))
    ratio=np.gradient(motor,np.asarray(q,float),edge_order=2)
    if error>1e-7:raise ValueError('Rear-drive rod length changed')
    report={'status':'sampled_planar_transmission_trial','samples':len(q),'group':group,
            'motor_position_mm':[m.real,m.imag],'motor_rear_offset_mm':float(dims['motor_rear_offset_mm']),
            'MN_mm':radius,'NP_mm':length,'AP_mm':abs(local),
            'motor_travel_deg':float(motor[-1]),'maximum_rigid_length_error_mm':error,
            'minimum_circle_height_squared_mm2':float(margin.min()),
            'minimum_output_moment_sine':float(output_sine.min()),'minimum_crank_moment_sine':float(crank_sine.min()),
            'motor_to_ADE_angle_derivative_range':[float(ratio.min()),float(ratio.max())],
            'scope':settings['scope']}
    return {'poses':xy.tolist(),'motor_deg':motor.tolist(),'motor_absolute_start_deg':float(motor_absolute[0]),
            'group':group,'settings':settings,'report':report}


def invert_motor(document,drive,motor_deg):
    """Independent circle closure from commanded motor angle back to ADE q."""
    a=complex(*next(n['initial_position_mm'] for n in document['nodes'] if n['id']=='a'))
    m=complex(*drive['report']['motor_position_mm'])
    radius=drive['report']['MN_mm'];length=drive['report']['NP_mm'];arm=drive['report']['AP_mm']
    theta=np.deg2rad(np.atleast_1d(np.asarray(motor_deg))+drive['motor_absolute_start_deg'])
    n=m+radius*np.exp(1j*theta)
    p0=complex(*drive['poses'][0][2]);n0=complex(*drive['poses'][0][1])
    branch=np.sign(_cross(n0-a,p0-a)) or 1
    p,margin=_circle(np.full(len(theta),a),n,arm,length,branch)
    if margin.min()<=1e-8:raise ValueError('Motor command reaches an ADE rocker toggle')
    q=-np.rad2deg(np.unwrap(np.angle((p-a)/(p0-a))))
    return q,np.stack([p.real,p.imag],axis=-1)
