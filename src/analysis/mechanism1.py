"""Exact A–H Mecha1 kinematics: AB fixed, ADE driven about A."""
from __future__ import annotations

import numpy as np

NAMES=tuple('abcdefgh')
DIMENSION_PAIRS={'L_ab':('a','b'),'L_bc':('b','c'),'L_cd':('c','d'),
    'L_ad':('a','d'),'L_ae':('a','e'),'L_de':('d','e'),'L_cg':('c','g'),
    'L_dg':('d','g'),'L_ef':('e','f'),'L_fg':('f','g'),'L_gh':('g','h'),'L_fh':('f','h')}


def _circle(a,b,ra,rb,sign):
    delta=b-a
    distance=np.maximum(abs(delta),1e-10)
    along=(ra*ra-rb*rb+distance*distance)/(2*distance)
    height_squared=ra*ra-along*along
    point=a+(along+1j*sign*np.sqrt(np.maximum(height_squared,0.)))*delta/distance
    return point,height_squared


def propagate(initial,q_deg):
    """Return points [pose,node,xy] and circle margins without changing dimensions.

    Negative margins identify impossible poses; callers must reject them rather
    than treating the clamped circle calculation as valid motion.
    """
    p={n:complex(*initial[n]) for n in NAMES}
    q=np.atleast_1d(np.asarray(q_deg,dtype=float))
    rotation=np.exp(-1j*np.deg2rad(q))
    a,b=p['a'],p['b']
    d=a+(p['d']-a)*rotation
    e=a+(p['e']-a)*rotation
    c0,d0,g0,f0,e0,h0=(p[n] for n in ('c','d','g','f','e','h'))
    sign_c=np.sign(np.imag(np.conj(b-d0)*(c0-d0))) or 1
    c,valid_c=_circle(d,b,abs(c0-d0),abs(c0-b),sign_c)
    cd=c0-d0 if abs(c0-d0)>1e-10 else 1e-10+0j
    g=d+(g0-d0)*(c-d)/cd
    sign_f=np.sign(np.imag(np.conj(g0-e0)*(f0-e0))) or 1
    f,valid_f=_circle(e,g,abs(f0-e0),abs(f0-g0),sign_f)
    fg=f0-g0 if abs(f0-g0)>1e-10 else 1e-10+0j
    h=g+(h0-g0)*(f-g)/fg
    positions=np.stack([np.full(len(q),a),np.full(len(q),b),c,d,e,f,g,h],axis=1)
    return np.stack([positions.real,positions.imag],axis=-1),np.r_[valid_c,valid_f]


def initial_positions(document):
    return {node['id']:np.array(node['initial_position_mm'],dtype=float) for node in document['nodes']}


def valid_sweep(document,maximum=90.,step=.25):
    """Track only the connected valid interval starting at the nominal pose."""
    if maximum<=0 or step<=0:
        raise ValueError('The sweep maximum and step must be positive')
    q=np.linspace(0.,maximum,max(3,int(np.ceil(maximum/step))+1))
    points,margin=propagate(initial_positions(document),q)
    margins=margin.reshape(2,-1).min(axis=0)
    failed=np.flatnonzero(margins<1e-8)
    stop=int(failed[0]) if len(failed) else len(q)
    if stop<3:
        raise ValueError('No connected nonsingular motion interval from the initial pose')
    q,points=q[:stop],points[:stop]
    # Independent invariant checks also catch branch or rigid-member mistakes.
    error=0.
    for dimension in document['dimensions']:
        a,b=(NAMES.index(n) for n in dimension['nodes'])
        error=max(error,float(abs(np.linalg.norm(points[:,a]-points[:,b],axis=-1)-dimension['value']).max()))
    if error>1e-7:
        raise ValueError(f'Rigid-body dimension error: {error:g} mm')
    return q,points,{'maximum_dimension_error_mm':error,'maximum_input_deg':float(q[-1]),
                      'requested_maximum_deg':float(maximum),'stopped_before_singularity':stop<len(margins)}
