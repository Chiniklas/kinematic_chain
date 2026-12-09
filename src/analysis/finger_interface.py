"""Mecha1 dorsal HI geometry and finite-size planar hand interference checks."""
import numpy as np
from mechanism1 import NAMES,DIMENSION_PAIRS


def hand_path(lengths,maxima,progress):
    heading=-np.deg2rad(np.atleast_1d(progress)[:,None]*np.cumsum(maxima))
    directions=np.stack((np.cos(heading),np.sin(heading)),axis=-1)
    joints=np.concatenate((np.zeros((len(heading),1,2)),np.cumsum(directions*np.asarray(lengths)[None,:,None],axis=1)),axis=1)
    normal=np.stack((-directions[:,:,1],directions[:,:,0]),axis=-1)
    return joints,normal


def attachment_geometry(lengths,maxima,progress):
    joints,normal=hand_path(lengths,maxima,progress)
    tangent=(joints[:,3]-joints[:,2])/float(lengths[2])
    return joints,(joints[:,2]+joints[:,3])/2,tangent,normal[:,-1]


def point_segment(p,a,b):
    v=b-a;fraction=np.clip(np.sum((p-a)*v,axis=-1)/np.maximum(np.sum(v*v,axis=-1),1e-15),0,1)
    return np.linalg.norm(p-a-fraction[...,None]*v,axis=-1)


def cross(a,b):return a[...,0]*b[...,1]-a[...,1]*b[...,0]


def segment_distance(a,b,c,d):
    overlap=np.all(np.maximum(np.minimum(a,b),np.minimum(c,d))<=np.minimum(np.maximum(a,b),np.maximum(c,d))+1e-12,axis=-1)
    hit=overlap&(cross(b-a,c-a)*cross(b-a,d-a)<=0)&(cross(d-c,a-c)*cross(d-c,b-c)<=0)
    distance=np.minimum.reduce((point_segment(a,c,d),point_segment(b,c,d),point_segment(c,a,b),point_segment(d,a,b)))
    return np.where(hit,0.,distance)


def hand_capsules(lengths,maxima,progress,widths,palm):
    joints,normal=hand_path(lengths,maxima,progress)
    offset=-normal*np.asarray(widths)[None,:,None]/2
    n=len(joints);center_y=-float(palm['width_mm'])/2
    a=np.concatenate((np.tile([-float(palm['length_mm']),center_y],(n,1))[:,None],joints[:,:3]+offset),axis=1)
    b=np.concatenate((np.tile([0.,center_y],(n,1))[:,None],joints[:,1:]+offset),axis=1)
    radii=np.r_[float(palm['width_mm'])/2,np.asarray(widths)/2]
    return a,b,radii


def hand_clearances(points,attachment,capsules,settings,gradients=False):
    """Exact segment/filled-triangle distances against all four hand capsules.

    HI has one explicit contact exemption: its final 4 mm at I against the
    I contact region against all hand capsules. No A mount or plate-interior exemption.
    Extra sampled signed distances supply descent directions during penetration.
    """
    ha,hb,hr=capsules;n=len(points)
    pairs=[tuple(NAMES.index(k) for k in pair) for pair in DIMENSION_PAIRS.values()]
    a=points[:,[pair[0] for pair in pairs]];b=points[:,[pair[1] for pair in pairs]]
    radius=float(settings['link_radius_mm']);plate_radius=float(settings['plate_edge_radius_mm'])
    exact=segment_distance(a[:,:,None,:],b[:,:,None,:],ha[:,None,:,:],hb[:,None,:,:])-radius-hr[None,None,:]
    values=[exact.reshape(n,-1)]
    # Solid plates: axis-to-filled-polygon, including containment and edge crossing.
    u=np.linspace(0,1,7)
    for ids in ((0,3,4),(3,2,6),(6,5,7)):
        poly=points[:,ids];pa=poly[:,None,:,:];pb=np.roll(poly,-1,axis=1)[:,None,:,:]
        distance=segment_distance(ha[:,:,None,:],hb[:,:,None,:],pa,pb).min(axis=2)
        starts=cross(pb-pa,ha[:,:,None,:]-pa);ends=cross(pb-pa,hb[:,:,None,:]-pa)
        inside=((starts>=0).all(axis=2)|(starts<=0).all(axis=2))|((ends>=0).all(axis=2)|(ends<=0).all(axis=2))
        values.append(np.where(inside,-distance,distance)-hr[None,:]-plate_radius)
        if gradients:
            samples=ha[:,:,None,:]+u[None,None,:,None]*(hb-ha)[:,:,None,:]
            pp=samples[:,:,:,None,:];aa=pa[:,:,None];bb=pb[:,:,None]
            dist=point_segment(pp,aa,bb).min(axis=-1);signs=cross(bb-aa,pp-aa)
            within=(signs>=0).all(axis=-1)|(signs<=0).all(axis=-1)
            values.append((np.where(within,-dist,dist)-hr[None,:,None]-plate_radius).reshape(n,-1))
    h=points[:,7];i=np.asarray(attachment);rod_radius=float(settings['HI_radius_mm'])
    delta=h-i;length=np.linalg.norm(delta,axis=1)
    trim=float(settings['I_contact_exclusion_mm'])
    end=i+delta*(np.minimum(trim/np.maximum(length,1e-12),.999))[:,None]
    full=segment_distance(h[:,None,:],end[:,None,:],ha,hb)-rod_radius-hr[None,:]
    values.append(full)
    if gradients:
        samples=a[:,:,None,:]+u[None,None,:,None]*(b-a)[:,:,None,:]
        sampled=point_segment(samples[:,:,:,None,:],ha[:,None,None,:,:],hb[:,None,None,:,:])-radius-hr[None,None,None,:]
        values.append(sampled.reshape(n,-1))
    return np.concatenate(values,axis=1)


def document_interface(document,q,points):
    if document.get('side_mount_attachment'):
        from side_mount import document_side_mount
        return document_side_mount(document,q,points)
    if not document.get('distal_interface'):return None
    motion=document['finger_motion'];lengths=[motion['phalanx_lengths_mm'][n] for n in ('proximal','middle','distal')]
    provenance=document['optimization_provenance']
    progress=np.interp(q,provenance['prescribed_input_schedule_deg'],provenance['passive_hand_progress_schedule'])
    # Replay the passive hand from fixed-HI closure, rather than stretching HI
    # through a linearly interpolated hand progress table.
    for _ in range(10):
        _,i,_,_=attachment_geometry(lengths,motion['target_end_flexion_deg'],progress)
        error=np.linalg.norm(points[:,7]-i,axis=1)-document['distal_interface']['HI_length_mm']
        eps=1e-5
        ip=attachment_geometry(lengths,motion['target_end_flexion_deg'],progress+eps)[1]
        im=attachment_geometry(lengths,motion['target_end_flexion_deg'],progress-eps)[1]
        derivative=(np.linalg.norm(points[:,7]-ip,axis=1)-np.linalg.norm(points[:,7]-im,axis=1))/(2*eps)
        progress=np.clip(progress-np.clip(error/np.where(abs(derivative)>1e-9,derivative,1e-9),-.01,.01),0.,1.)
    hand,i,tangent,normal=attachment_geometry(lengths,motion['target_end_flexion_deg'],progress)
    delta=points[:,7]-i;distance=np.linalg.norm(delta,axis=1)
    if abs(distance-document['distal_interface']['HI_length_mm']).max()>1e-5:raise ValueError('The selected HI/hand motion cannot close')
    settings=document['distal_interface']['collision_model']
    caps=hand_capsules(lengths,motion['target_end_flexion_deg'],progress,[document['distal_interface']['human_widths_mm'][n] for n in ('proximal','middle','distal')],document['distal_interface']['palm'])
    clearance=hand_clearances(points,i,caps,settings).min(axis=1)
    return {'hand':hand.tolist(),'I':i.tolist(),'progress':progress.tolist(),
            'length_mm':float(document['distal_interface']['HI_length_mm']),
            'closure_error_mm':abs(distance-document['distal_interface']['HI_length_mm']).tolist(),
            'normal_deviation_deg':np.rad2deg(np.arcsin(np.clip(abs(np.sum(delta*tangent,axis=1))/np.maximum(distance,1e-12),0,1))).tolist(),
            'clearance_mm':clearance.tolist(),'capsule_starts':caps[0].tolist(),'capsule_ends':caps[1].tolist(),'capsule_radii_mm':caps[2].tolist()}
