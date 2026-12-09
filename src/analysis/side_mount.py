"""Passive, anatomically bounded hand configurations for a direct H side pin.

A single pin leaves one passive hand freedom. Least-change projection chooses
one compatible monotonic branch; no fixed DIP/PIP ratio or active hand drive
is assumed. This is kinematic compatibility, not a passive stiffness model.
"""
import numpy as np
from scipy.optimize import least_squares
from mechanism1 import NAMES, DIMENSION_PAIRS
from finger_interface import segment_distance, point_segment, cross
def passive_hand(lengths, angles_deg, distal_fraction=0.5):
    heading = -np.deg2rad(np.cumsum(angles_deg, axis=1))
    directions = np.stack((np.cos(heading), np.sin(heading)), axis=-1)
    joints = np.concatenate((np.zeros((len(heading), 1, 2)), np.cumsum(directions * np.asarray(lengths)[None, :, None], axis=1)), axis=1)
    return (joints, joints[:, 2] + distal_fraction * (joints[:, 3]-joints[:, 2]))

def solve_passive_hand(lengths, maxima, targets, reference, fix_start=True, fix_end=True, distal_fraction=0.5):
    effective = np.asarray(lengths) * [1.0, 1.0, distal_fraction]
    upper = np.deg2rad(maxima)
    reference = np.deg2rad(reference)
    result = np.zeros_like(reference)

    def endpoint(theta):
        heading = -np.cumsum(theta)
        v = effective[:, None] * np.c_[np.cos(heading), np.sin(heading)]
        rem = np.flip(np.cumsum(np.flip(v, axis=0), axis=0), axis=0)
        jac = np.stack((rem[:, 1], -rem[:, 0]), axis=0)
        return (v.sum(axis=0), jac)
    error = []
    for k, target in enumerate(targets):
        if k == 0 and fix_start:
            theta = np.zeros(3)
        elif k == len(targets) - 1 and fix_end:
            theta = upper.copy()
        else:
            low = result[k - 1] if k else np.zeros(3)
            free = np.flatnonzero(upper - low > 1e-10)
            theta = low.copy()
            if len(free):
                guess = np.clip(reference[k, free], low[free] + 1e-12, upper[free] - 1e-12)

                def residual(z):
                    t = low.copy()
                    t[free] = z
                    return np.r_[endpoint(t)[0] - target, (z - reference[k, free]) * 1e-07]

                def jacobian(z):
                    t = low.copy()
                    t[free] = z
                    return np.r_[endpoint(t)[1][:, free], np.eye(len(free)) * 1e-07]
                fit = least_squares(residual, guess, jac=jacobian, bounds=(low[free], upper[free]), max_nfev=40, ftol=1e-12, xtol=1e-12, gtol=1e-12)
                theta[free] = fit.x
        result[k] = theta
        error.append(np.linalg.norm(endpoint(theta)[0] - target))
    degrees=np.rad2deg(result)
    hand,_=passive_hand(lengths,degrees,distal_fraction)
    return degrees,hand,np.array(error)


def palm_box_vertices(palm):
    xmax=float(palm.get('front_x_mm',0.)); xmin=xmax-float(palm['length_mm'])
    ymax=float(palm.get('top_y_mm',0.)); ymin=ymax-float(palm['width_mm'])
    return np.array([[xmin,ymin],[xmax,ymin],[xmax,ymax],[xmin,ymax]])


def _box_signed_separation(poly,box,distance,intersecting):
    # SAT supplies a descent direction during penetration; positive clearances
    # retain the exact Euclidean distance used by independent acceptance.
    edges=np.roll(poly,-1,axis=-2)-poly
    normals=np.stack((-edges[...,1],edges[...,0]),axis=-1)
    norm=np.linalg.norm(normals,axis=-1,keepdims=True)
    normals=np.where(norm>1e-12,normals/np.maximum(norm,1e-12),np.array([1.,0.]))
    axes=np.concatenate((np.broadcast_to(np.eye(2),poly.shape[:-2]+(2,2)),normals),axis=-2)
    projected=np.einsum('...vi,...ai->...av',poly,axes)
    obstacle=np.einsum('vi,...ai->...av',box,axes)
    gap=np.maximum(projected.min(axis=-1)-obstacle.max(axis=-1),obstacle.min(axis=-1)-projected.max(axis=-1)).max(axis=-1)
    return np.where(intersecting&(gap<=0.),gap,distance)


def palm_box_clearances(points,palm,settings):
    """Conservative bounding rectangle of the existing rounded 3D palm."""
    points=np.asarray(points); box=palm_box_vertices(palm); ba=box;bb=np.roll(box,-1,axis=0)
    xmin,ymin=box[0];xmax,ymax=box[2]
    inside=lambda v: ((v[...,0]>=xmin)&(v[...,0]<=xmax)&(v[...,1]>=ymin)&(v[...,1]<=ymax))
    pairs=[tuple(NAMES.index(n) for n in pair) for pair in DIMENSION_PAIRS.values()]
    a=points[:,[i for i,j in pairs]];b=points[:,[j for i,j in pairs]]
    distance=segment_distance(a[:,:,None],b[:,:,None],ba,bb).min(axis=2)
    signed=_box_signed_separation(np.stack((a,b),axis=-2),box,distance,inside(a)|inside(b)|(distance<1e-10))
    values=[signed-settings['link_radius_mm']]
    for ids in ((0,3,4),(3,2,6),(6,5,7)):
        pa=points[:,ids];pb=np.roll(pa,-1,axis=1)
        distance=segment_distance(pa[:,:,None],pb[:,:,None],ba,bb).min(axis=(1,2))
        signs=cross((pb-pa)[:,:,None],box[None,None]-pa[:,:,None])
        contained=((signs>=0).all(axis=1)|(signs<=0).all(axis=1)).any(axis=1)|inside(pa).any(axis=1)
        signed=_box_signed_separation(pa,box,distance,contained|(distance<1e-10))
        values.append((signed-settings['plate_edge_radius_mm'])[:,None])
    return np.concatenate(values,axis=1)


def palm_clearances(points, palm, settings, gradients=False):
    """Finite rods and filled triangles versus the side-view palm capsule."""
    if settings.get('shape')=='hand_model_sagittal_box':return palm_box_clearances(points,palm,settings)
    points = np.asarray(points)
    start = np.array([-float(palm['length_mm']), 0.])
    end = np.zeros(2)
    radius = float(palm['width_mm']) / 2
    pairs = [tuple(NAMES.index(n) for n in pair) for pair in DIMENSION_PAIRS.values()]
    a = points[:, [i for i, _ in pairs]]
    b = points[:, [j for _, j in pairs]]
    values = [segment_distance(a, b, start, end) - radius - settings['link_radius_mm']]
    for ids in ((0, 3, 4), (3, 2, 6), (6, 5, 7)):
        pa = points[:, ids]
        pb = np.roll(pa, -1, axis=1)
        distance = segment_distance(start, end, pa, pb).min(axis=1)
        signs_a = cross(pb-pa, start-pa)
        signs_b = cross(pb-pa, end-pa)
        inside = ((signs_a >= 0).all(axis=1) | (signs_a <= 0).all(axis=1)
                  | (signs_b >= 0).all(axis=1) | (signs_b <= 0).all(axis=1))
        values.append((np.where(inside, -distance, distance) - radius - settings['plate_edge_radius_mm'])[:, None])
    if gradients:
        samples = a[:, :, None] + np.linspace(0, 1, 7)[None, None, :, None] * (b-a)[:, :, None]
        values.append((point_segment(samples, start, end) - radius - settings['link_radius_mm']).reshape(len(points), -1))
    return np.concatenate(values, axis=1)


def document_side_mount(document,q,points):
    motion=document['finger_motion'];provenance=document['optimization_provenance']
    lengths=np.array([motion['phalanx_lengths_mm'][n] for n in ('proximal','middle','distal')])
    fraction=document['side_mount_attachment']['longitudinal_fraction']
    limits=np.array(motion['target_end_flexion_deg']);schedule=np.array(provenance['passive_hand_angles_deg'])
    reference=np.stack([np.interp(q,provenance['prescribed_input_schedule_deg'],schedule[:,j]) for j in range(3)],axis=1)
    angles,hand,error=solve_passive_hand(lengths,limits,points[:,7],reference,fix_start=abs(q[0])<1e-8,fix_end=abs(q[-1]-provenance['terminal_input_deg'])<1e-8,distal_fraction=fraction)
    if error.max()>1e-5:raise ValueError('Direct H pin cannot close on the selected passive hand branch')
    width=np.array([document['side_mount_attachment']['human_widths_mm'][n] for n in ('proximal','middle','distal')])
    palm=document['side_mount_attachment']['palm'];n=len(q)
    ca=np.concatenate((np.tile([-palm['length_mm'],0.],(n,1))[:,None],hand[:,:3]),axis=1)
    cb=np.concatenate((np.zeros((n,1,2)),hand[:,1:]),axis=1)
    # Round the distal skin inward so its outer tip coincides with the measured fingertip.
    distal_tangent=(hand[:,3]-hand[:,2])/lengths[2]
    cb[:,-1]=hand[:,3]-distal_tangent*(width[-1]/2)
    radii=np.r_[palm['width_mm']/2,width/2]
    palm_settings=document['side_mount_attachment'].get('palm_collision')
    palm_polygon=None
    if palm_settings and palm_settings.get('shape')=='hand_model_sagittal_box':
        palm_polygon=palm_box_vertices(palm).tolist()
        tangent=(hand[:,1:]-hand[:,:-1])/lengths[None,:,None]
        normal=np.stack((-tangent[:,:,1],tangent[:,:,0]),axis=-1)
        half=width[None,:,None]/2
        ca[:,1:]=hand[:,:-1]+half*tangent-half*normal
        ca[:,1]=hand[:,0]-half[:,0]*normal[:,0]  # Rounded knuckle overlaps the palm, as in the 3D knuckle pad.
        cb[:,1:]=hand[:,1:]-half*tangent-half*normal
        radii[0]=0.
        ca[:,0]=[palm_polygon[0][0],-palm['width_mm']/2]
        cb[:,0]=[palm_polygon[1][0],-palm['width_mm']/2]
    clearance=palm_clearances(points,palm,palm_settings).min(axis=1).tolist() if palm_settings else None
    return {'kind':'direct_pin','hand':hand.tolist(),'hand_angles':angles.tolist(),
            'attachment_point':(hand[:,2]+fraction*(hand[:,3]-hand[:,2])).tolist(),'progress':(np.asarray(q)/provenance['terminal_input_deg']).tolist(),
            'closure_error_mm':error.tolist(),'palm_polygon_mm':palm_polygon,'palm_clearance_mm':clearance,'clearance_mm':None,'normal_deviation_deg':None,
            'capsule_starts':ca.tolist(),'capsule_ends':cb.tolist(),'capsule_radii_mm':radii.tolist(),
            'joint_limit_overshoot_deg':np.maximum(angles-limits,0).max(axis=1).tolist(),
            'minimum_joint_flexion_deg':angles.min(axis=1).tolist(),
            'minimum_joint_increment_deg':np.min(np.diff(angles,axis=0),axis=1).tolist()}
