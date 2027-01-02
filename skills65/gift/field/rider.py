"""A single shared riding network for pedal, coast, prepare and braking.
At inference all cases execute the same dense layers. No per-action weights.
"""
from __future__ import annotations
from pathlib import Path
from functools import lru_cache
import numpy as np
from cadence import unit
ROOT=Path(__file__).resolve().parent
def controls(contact,theta,rpm,stand,steer,lean,grade,power,compact,glide,brake=0.,front=.25,pressure=1.,prepare=0.,anticipation=0.):
    x=np.asarray(theta,dtype=float)
    speed=np.asarray(rpm,dtype=float)
    w=np.asarray(glide,dtype=float)
    u=np.clip(np.asarray(brake,dtype=float),0.,1.)
    severity=np.asarray(pressure,dtype=float)*np.sin(np.pi*u)**2
    # The same contact geometry and posture space applies to every frame.
    # The controller may use fractional pedalling pressure, seating and brake.
    v=[(contact.halfbar-.249)/.085,(contact.height-.642)/.102,
       (contact.reach-.429)/.165,(contact.pelvis-.621)/.112,(contact.setback-.130)/.061,
       (speed-85.)/26.*(1.-w),stand*2.-1.,steer,lean,grade,power,compact,
       w*1.42-.71,severity,severity*(2.*front-1.),(u-.5)*2.5*severity,
       (u-.5)*5.*severity*(front-.5),prepare,anticipation]
    for i,gain in enumerate([1.,.68,.36],start=1):
        v.extend([np.cos(i*x)*gain,np.sin(i*x)*gain])
    return np.stack(np.broadcast_arrays(*[np.atleast_1d(np.asarray(a,dtype=float))for a in v]),axis=-1)
@lru_cache(1)
def parameters():
    with np.load(ROOT/'weights/riding.npz',allow_pickle=False)as data:return dict(data.items())
def field(x,weights=None):
    if weights is None:weights=parameters()
    v=x
    for i in range(int(weights['layers'])):
        v=v@weights[f'w{i}']+weights[f'b{i}']
        if i!=int(weights['layers'])-1:v=v/(1.+np.exp(-v))
    z=v*weights['yscale']+weights['mean']
    z=z.reshape(*z.shape[:-1],-1,3)
    z[...,1:,:]=unit(z[...,1:,:])
    return z
