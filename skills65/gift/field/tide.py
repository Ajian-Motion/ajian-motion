"""Conditioned periodic fields for aquatic motion. NumPy-only inference.
Coordinates are pelvis-relative and expressed about the trajectory tangent.
The outputs are unit directions, independent of proportions. A phase of zero
means maximum forward extension of the right arm (one-arm: active arm);
in a stationary scull the phase is tied to outward sweep instead.
"""
from __future__ import annotations
from pathlib import Path
import numpy as np
from functools import lru_cache
from dataclasses import dataclass
from typing import Optional
TAU=np.pi*2
BINS=7
SIZE=19
LEGS=(10,11,12,16,17,18)
GAINS=np.array([6.,1.52,1.1,.8,.85,.71,.62,1.,.95,.6,1.12,1.06,.7,1.,.95,.6,1.12,1.06,.7])
W=Path(__file__).resolve().parent/'weights'
KINDS=('crawl','breast','tread','submerge','side')
def unit_vec(x):return x/np.maximum(np.linalg.norm(x,axis=-1,keepdims=True),1.e-8)
def reflection(y):
    return y[...,np.r_[0:7,13:19,7:13],:]*np.array([-1,1,1])*np.array([1,1,-1,-1]+[1]*15)[:,None]
def conditions(task,hz,steer,beats,reach,depth,body,effort=0.):
    """Cadence, signed steering in deg/s, full kick cycles, reach, estimated
    down-facing fraction and torso angle (degrees from vertical)."""
    hz,steer,beats,reach,depth,body,effort=np.broadcast_arrays(*[np.atleast_1d(f).astype(float)
                  for f in [hz,steer,beats,reach,depth,body,effort]])
    turn=steer/128.
    fields=[(hz-.80)/.23,turn,abs(turn),np.maximum(0.,effort),np.maximum(0.,-effort)]
    if task=='crawl':fields+=[(depth-.38)/.36,(beats-2.50)*1.45,(body-66.)/12.]
    if task=='breast':fields+=[(depth-.08)/.48,(reach-.74)/.23,(body-56.)/13.]
    if task=='tread':fields+=[(depth+.15)/.38,(body-7.)/6.]
    if task=='submerge':fields+=[(depth-.62)/.36,(reach-.83)/.18,(body-80.)/10.]
    if task=='side':fields+=[(body-44.)/15.,(beats-1)*1.15]
    return np.column_stack(fields)
def tread_drive(x):
    rate=x[:,0]*.23+.8
    weight=np.maximum(ease((rate-.91)/.24),ease((x[:,2]-.18)/.78))
    return np.stack([weight*2.-1.,x[:,1]*.25],axis=1)
def speculate(weights,x):
    if 'drive' in weights:x=tread_drive(x)
    u=x
    if 'w0' in weights:
        d=np.tanh(x@weights['w0']+weights['b0'])
        u=np.concatenate([u,d],axis=-1)
    return ((u@weights['w']+weights['b'])*weights['gain'])@weights['basis']+weights['mean']
def unpack(data):
    coeff=data[:,:-2].reshape(len(data),1+2*BINS,SIZE,3)
    coeff=coeff/GAINS[None,None,:,None]
    tau=np.arctan2(data[:,-1],data[:,-2])
    return coeff,tau
def evaluate(data,phase,task,beats,leg_phase=None):
    """Reconstruct a phase spline from low harmonics. For alternating kicks
    retain separate *leg* and *arm* oscillators, with learned phase relation.
    This also permits continuous tempo changes without restarting a cycle.
    """
    c,tau=unpack(data)
    ph=TAU*np.asarray(phase).reshape(-1)
    k=np.arange(1,BINS+1)
    rot=ph[:,None]*k
    C=c[:,1:1+BINS];S=c[:,1+BINS:]
    def w(a,b,x):
        return np.einsum('nh,nhrd->nrd',np.cos(x),a)+np.einsum('nh,nhrd->nrd',np.sin(x),b)
    p=c[:,0]+w(C,S,rot)
    if task=='crawl':
        psi=ph*beats if leg_phase is None else TAU*np.asarray(leg_phase).reshape(-1)
        t=psi+tau
        f=np.column_stack([ph,t,2.*t])
        p[:,LEGS]=c[:,0,LEGS,:]+w(C[:,:3,LEGS,:],S[:,:3,LEGS,:],f)
    p[:,1:]=unit_vec(p[:,1:])
    return p
@lru_cache(None)
def weights(task):
    if task not in KINDS:raise ValueError(task)
    with np.load(W/(task+'.npz'),allow_pickle=False) as f:return dict(f.items())
def ease(x):
    a=np.clip(x,0,1)
    return a*a*(3.-2.*a)
@dataclass(frozen=True)
class Request:
    """Continuous controls. pace 0..1, turn in deg/s; 'mirror' swaps body
    sides and leaves the world route unchanged. No motion asset or seed pose."""
    kind:str='crawl'
    pace:float=.50
    turn:float=0.
    mirror:bool=False
    rate:Optional[float]=None
    reach:Optional[float]=None
    breath:Optional[float]=None
    beats:Optional[int]=None
    speed:Optional[float]=None
    def settings(self):
        a=np.clip(np.asarray(self.pace,dtype=float),0,1)
        k=self.kind
        if k not in KINDS:raise ValueError(k)
        t=np.asarray(self.turn,dtype=float)*(-1 if self.mirror else 1)
        b=np.abs(t)/125.
        # Inference defaults set a target stroke, not bone positions.
        if k=='crawl':
            beats=3 if self.beats is None else self.beats
            if beats not in (2,3):raise ValueError('beats must be 2 or 3 alternate leg cycles')
            h=.493+.364*a
            v=1.32+.78*a;d=.605+.11*a;s=.93-.05*a
            if self.breath is not None:d=np.clip(self.breath,.20,.76)
            pitch=61.+18.*d+2.*a-6.*b
        elif k=='breast':
            beats=1;h=.625+.30*a;v=.78+.94*a;d=.095;s=.53+.371*a;pitch=60.-1.5*a-3.*b
        elif k=='tread':
            beats=1;h=.72+.20*a;v=0.*a;d=-.061;s=.33;pitch=8.3+.2*a
        elif k=='submerge':
            beats=1;h=.554+.37*ease(np.minimum(1.,a*1.65))-.302*ease((a-.64)/.36)
            v=.79+1.41*a;d=.34+.61*ease(a*1.18);s=.74+.23*ease(a*1.5);pitch=75.6+11.5*a
        elif k=='side':
            beats=1 if self.beats is None else self.beats
            if beats not in (1,2):raise ValueError('side stroke has one or two kick cycles')
            h=.74+.14*a;v=.94+.68*a;d=.25;s=.34;pitch=56.+5.*a if beats==2 else 30.+12.*a
        if self.rate is not None:h=self.rate
        if self.reach is not None:s=self.reach
        if self.speed is not None:v=self.speed
        x=conditions(k,h,t,beats,s,d,pitch)
        if np.any(~np.isfinite(x)) or np.any(~np.isfinite(v)) or np.any(np.asarray(v)<0) or np.any(np.asarray(h)<=0):
            raise ValueError('invalid controls')
        return x,beats,np.asarray(h,dtype=float),np.asarray(v,dtype=float)
    def at(self,phase,leg_phase=None):
        x,b,_,_=self.settings()
        y=evaluate(speculate(weights(self.kind),x),phase,self.kind,b,leg_phase)
        return reflection(y) if self.mirror else y
