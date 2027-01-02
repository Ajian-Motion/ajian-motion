"""One conditional aquatic field. No lookup by style at inference.
Inputs are stroke phases and continuous intentions in the swimmer's moving frame.
"""
from __future__ import annotations
from pathlib import Path
from functools import lru_cache
import numpy as np
TAU=2*np.pi
DIR=Path(__file__).parent
def unit(a):return a/np.maximum(np.linalg.norm(a,axis=-1,keepdims=True),1.e-7)
def ramp(x):
    q=np.clip(x,0.,1.);return q**2*(3.-2.*q)
def smooth5(x):
    q=np.clip(x,0.,1.);return q**3*(10.-15.*q+6.*q**2)
def features(phi,hz,forward=1.,sub=0.,alternate=0.,single=0.,beats=1.,turn=0.,
             head=.09,reach=.72,effort=0.,face=0.,start=0.,dive=0.,kick_offset=0.,pivot=0.,stress=0.):
    """No poses, joint coordinates, sequence keys or library references.
    Phase is in full arm cycles, beats counts full alternating kick cycles.
    """
    t=TAU*np.asarray(phi)
    q=beats*t+kick_offset
    a=alternate;k=single
    ready=1.-forward
    columns=[forward-.5,sub,a,k,(hz-.770)/.262,(beats-1.)*.58,turn/120.,
       (head-.32)*1.8,(reach-.722)*3.,effort,face,start,dive,pivot,stress,
       sub*forward,a*turn/125.,start*turn/93.,a*head,ready*turn/98.]
    for j,c in enumerate([1.,.77,.58,.41,.228],1):
        columns.extend([c*np.cos(j*t),c*np.sin(j*t)])
    columns.extend([a*np.cos(q),a*np.sin(q),.7*a*np.cos(2.*q),.7*a*np.sin(2.*q),
                    a*np.cos(t),a*np.sin(t),ready*np.cos(t),ready*np.sin(t),
                    sub*np.cos(t),sub*np.sin(t)])
    return np.stack(np.broadcast_arrays(*[np.atleast_1d(x) for x in columns]),axis=-1)
@lru_cache(1)
def weights():
    with np.load(DIR/'weights'/'aquatics.npz',allow_pickle=False)as f:return dict(f.items())
def predict(x,m=None):
    if m is None:m=weights()
    z=x
    count=int(m['layers'])
    for j in range(count):
        z=z@m[f'w{j}']+m[f'b{j}']
        if j<count-1:z=z/(1.+np.exp(-z))
    y=(z*m['yscale']+m['mean']).reshape(*z.shape[:-1],19,3)
    y[...,1:,:]=unit(y[...,1:,:])
    return y
def mirror(x):
    return x[...,np.r_[0:7,13:19,7:13],:]*np.array([-1.,1.,1.])*np.array([1,1,-1,-1]+[1]*15)[:,None]
def turn_mask(phi,interval=3,lead=1):
    if not interval:return np.zeros_like(phi)
    j=np.rint((phi-.125)*2).astype(int)
    distance=np.abs((phi-.125)*2-j)
    return (((j-lead)%interval)==0)*ramp((.53-distance)/.30)*(2*(j%2)-1)
def transition(u,kind):
    """Dimensionless timing of an intent. Actual limb timing is predicted."""
    u=np.clip(u,0.,1.)
    onset=np.zeros_like(u)
    arrive=np.zeros_like(u)
    move=np.ones_like(u)
    sub=np.zeros_like(u)
    if kind=='start':
        move=ramp((u-.05)/.585)
        onset=np.sin(np.pi*u)**2
    elif kind=='stop':
        move=1.-ramp((u-.04)/.515)
        onset=-np.sin(np.pi*u)**2
    elif kind=='dive':
        sub=ramp((u-.08)/.602)
        arrive=np.sin(np.pi*u)**2
    elif kind=='rise':
        sub=1.-ramp((u-.175)/.66)
        arrive=-np.sin(np.pi*u)**2
    else:raise ValueError(kind)
    return move,sub,onset,arrive
