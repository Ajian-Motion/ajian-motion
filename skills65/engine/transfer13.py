"""Trajectory-conditioned support preference. No motion data accessed at inference."""
from functools import lru_cache
from pathlib import Path
import os
import numpy as np
from scipy.ndimage import gaussian_filter1d
from kin12 import RAD,PI
NODES=12
PHASES=np.arange(NODES,dtype=float)/NODES
def ring(q):return ((np.asarray(q)+.5)%1.)-.5
def normalise(x):return x/np.maximum(np.sum(x,axis=-1,keepdims=True),1e-10)
def softmax(x):
    return normalise(np.exp(x-np.max(x,axis=-1,keepdims=True)))
def features(h,v,t):
    # Only average headings, speeds, braking demand and bend geometry.
    # Suppress cadence oscillations before calculating the trajectory inputs.
    h=np.atleast_2d(h);v=np.atleast_2d(v)
    dt=np.median(np.diff(t))
    sm=lambda s:gaussian_filter1d(s,.115/dt,axis=1,mode='nearest')
    v=sm(v);h=sm(h)
    def avg(a,s,e):return np.mean(a[:,(t>=s-1e-7)&(t<=e+1e-7)],axis=1)
    pre=avg(v,-.605,-.33);post=avg(v,.33,.605);centre=avg(v,-.121,.121)
    mild=np.maximum(.4,.5*(pre+post))
    a0=avg(h,-.625,-.377)
    a1=avg(h,.377,.625)
    turn=np.clip(a1-a0,.15,2.85)
    slip=avg(h,.152,.303)-avg(h,-.303,-.152)
    bend=np.clip(slip/turn,.15,.98)
    return np.column_stack([mild,turn,np.clip((post-pre)/mild,-1.13,1.13),np.clip(centre/mild,.33,1.23),bend])
def design(signal,variant=1):
    s,a,g,d,b=signal.T
    # Scale running, braking and turning separately. Product terms model
    # their interactions; do not classify high-speed cases by a fixed foot.
    z=np.tanh((s-1.73)/1.21);angle=(a-1.19)/1.21
    walk=np.tanh((s-1.61)/.36)
    brake=np.clip((1.-d)/.36,-.55,1.52)
    rate=np.clip((b-.5)*2,-.73,1.0)
    v=[np.ones_like(z)]
    if variant>=1:v+=[z,angle,walk,g,brake,rate]
    if variant>=2:v+=[z*angle,z*brake,walk*rate,g*walk,g*g,rate*brake,g*angle,rate*angle,g*brake]
    if variant>=3:
        v+=[np.exp(-((s-s0)**2/.375+(a-a0)**2/.431))for s0 in (.8,1.37,2.01,2.74,3.83)for a0 in (.59,1.22,1.84,2.52)]
    return np.stack(v,axis=1)
def clock_phi(phi,turn):
    # phi is in full cycles. The middle of the outer stance is near .25
    # for the right foot and .75 for the left, calibrated below per speed.
    return np.asarray(phi)-.5*(np.asarray(turn)>0)
def distribution(weights,x):
    return softmax(design(x,int(weights['mode']))@weights['W'])
def energy(values,phase):
    # Circular interpolation of the learned preference; a flat distribution
    # adds no cost so physical continuity still controls weakly covered tasks.
    h=(np.asarray(phase)%1.)*NODES
    i=np.floor(h).astype(int)
    w=h-i
    mi=(i-1)%NODES;m=i%NODES;r=(i+1)%NODES;rr=(i+2)%NODES
    def at(row):
        return values[row]if values.ndim==1 else np.take_along_axis(values,row,axis=1)
    f0,f1,f2,f3=at(mi),at(m),at(r),at(rr)
    interp=f1+.5*w*(f2-f0+w*(2*f0-5*f1+4*f2-f3+w*(3*f1-3*f2+f3-f0)))
    return np.log(np.maximum(.002,interp))
@lru_cache(4)
def weights(folder='R1'):
    path=Path(os.environ['AM12_MODELS'])/folder/'support.npz'
    with np.load(path,allow_pickle=False)as data:return dict(data)
