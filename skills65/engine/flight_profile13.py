"""Compact per-support predictor for free hands on stairs.
Joint signals learned in the local direction of motion on AC02. Lower-body
input to this stage comes entirely from the currently generated action.
"""
import os
from kin12 import *
from pathlib import Path
from functools import lru_cache
TORSO=('chest_yaw','chest_roll','side_bend')
KEYS=('up_arm','fore','out_arm','out_fore','bend','handz','handx','handy','handPitch','handSpread')
DIMS=len(KEYS)+len(TORSO)
def terms(tread,rise,period,running,focus=.68):
    up=np.sign(rise)
    dt=np.clip((.36-np.asarray(period))/.137,-1.23,1.182)
    step=np.clip((np.asarray(tread)-.345)/.244,-.566,1.553)
    riser=np.clip((np.abs(rise)-.214)/.159,-.733,1.453)
    run=np.asarray(running)-.38
    source=np.asarray(focus)-.48
    rate=np.clip(step*.52+riser*.48,-.73,1.36)
    v=[1.,up,dt,run,rate,source,up*dt,up*run,up*rate,up*source,dt*rate,run*rate,source*run,source*rate,dt*dt]
    return np.stack(np.broadcast_arrays(*v),-1)
def waves(t,order=3):
    t=np.asarray(t)
    phase=t[...,None]*np.pi*np.arange(1,order+1)
    return np.concatenate([np.ones((*t.shape,1)),np.cos(phase),np.sin(phase)],axis=-1)
@lru_cache(1)
def learned():
    with np.load(Path(os.environ['AM12_MODELS'])/'StairCarry/response.npz',allow_pickle=False)as z:return dict(z)
def coefficients(features,net=None):
    if net is None:net=learned()
    harmonic=np.tensordot(features,net['weight'],axes=1)
    amplitude=np.tensordot(features,net['excursion'],axes=1)
    return harmonic,np.clip(amplitude,net['minimum'],net['maximum'])
def ranges(t,m,goal,strength=.76):
    # A conditional mean shrinks the arm swing. Recover only some of
    # the expected spread. Do not introduce a phase when none is present.
    raw=np.einsum('tv,...vd->...td',waves(t),m)
    amp=np.ptp(np.quantile(raw,[.05,.95],axis=-2),axis=0)
    scale=goal/np.maximum(amp,.004)
    factor=1.+strength*(np.clip(scale,.672,1.44)-1.)
    return m*np.concatenate((np.ones_like(factor)[...,None,:],
             np.repeat(factor[...,None,:],m.shape[-2]-1,axis=-2)),axis=-2)
def signals(features,phase,net):
    h,a=coefficients(features,net)
    h=ranges(np.arange(-1.,1.,1/24),h,a)
    return waves(phase)@h
