"""Ajian Motion. Public entry for the single-actor dribble.
All time values in seconds, speeds in m/s, headings in degrees. Right is positive.
"""
from court_ball import Request, scene, Record
import numpy as np
from dataclasses import asdict

def _knots(data,label,seconds):
    pairs=tuple(tuple(map(float,q)) for q in data)
    if not pairs:return ()
    if len(pairs)<2 or any(len(z)!=2 for z in pairs):raise ValueError(label+' expects at least two (time, value) pairs')
    a=np.asarray(pairs)
    if not np.isfinite(a).all() or np.any(np.diff(a[:,0])<=0) or a[0,0]<0 or a[-1,0]>seconds+.001:
        raise ValueError('invalid times or values in '+label)
    if label=='headings' and np.max(np.abs(np.diff(a[:,1])))>180:
        raise ValueError('provide continuous unwrapped headings in degrees')
    return pairs

def dribble(*,seconds=5.617,hand=1,speed=1.39,speeds=(),headings=(),radius=.106,
            tempo=1.,seed=341,phase=.12,arc_lift=0.,life=.923,variation=0.,model='court',
            glance=.21,base='D_multi',attention=None,**tuning):
    """Generate a new track on the public skeleton and a synchronized sphere track.
    A frame at time t=0 is included. The motion is an ongoing one-hand dribble,
    not a pickup, crossover or stop. Call .actor.finish() for [frames,207].
    The stage retains the synchronized prop and labeled contacts.
    """
    now=np.asarray([seconds,hand,speed,radius,tempo,phase,arc_lift,life,glance],float)
    if not np.isfinite(now).all():raise ValueError('non-finite conditions')
    if not (0<=glance<=1. and .0<=life<=1.5):raise ValueError('glance or life out of range')
    if attention is None:attention=.693 if model in ('court','court_route') else 0.
    if not 0<=attention<=1.:raise ValueError('invalid attention')
    if not 0<=phase<=1.:raise ValueError('initial phase must be in [0,1]')
    if type(seed) is not int or seed<0:raise ValueError('non-negative integer seed required')
    extra=dict(partner_arm=.794,torso=.85,pad=True,match=.747,extension=1.76,space=.46,arc=.41,traction=.362)
    bad=set(tuning)-set(extra)
    if bad:raise ValueError('unknown solver options '+str(sorted(bad)))
    extra.update(tuning)
    sp=_knots(speeds,'speeds',seconds)
    route=_knots(headings,'headings',seconds)
    spec=Request(seconds=seconds,hand=hand,speed=speed,speeds=sp,headings=route,
        tempo=tempo,radius=radius,life=life,expert=model,seed=seed,lead=phase,
        version=base,arc_lift=arc_lift,variation=variation,attention=attention,**extra)
    z=scene(spec,glance=glance)
    z.stage.meta['parameters']=asdict(spec)
    z.stage.meta['wrist']=35 if hand>0 else 9
    return z
