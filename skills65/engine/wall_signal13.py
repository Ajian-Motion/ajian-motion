"""Short basis functions for the transition out of back support.
The supervised inputs are wall stance and pelvis load. No search at inference.
"""
import os
from pathlib import Path
from functools import lru_cache
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d

HORIZON=np.linspace(-1.22,1.09,12)
ELEMENTS=('travel','hip_tilt','spine','pitch3','clav_rel','lead','base_x','bend','bend2','height','arm','prep_height')
def conditions(brace,stepback):
    z=np.clip((np.asarray(stepback)-.155)/.087,-.98,1.43)
    s=np.asarray(brace,dtype=float)-.375
    return np.stack(np.broadcast_arrays(1.,s,z,s*z,z*z-.35),axis=-1)
def profile(phase):
    ph=np.clip(phase,HORIZON[0],HORIZON[-1])
    raw=np.exp(-.5*((ph[...,None]-HORIZON)/.162)**2)
    return raw/np.sum(raw,axis=-1,keepdims=True)

@lru_cache(1)
def wall_parameters():
    with np.load(Path(os.environ['AM12_MODELS'])/'WallRelease/frame.npz',allow_pickle=False)as z:return dict(z)

def lookup(u,brace,offset,coeff=None):
    if coeff is None:coeff=wall_parameters()
    vector=conditions(brace,offset)
    values=np.einsum('...c,cwh->...wh',vector,coeff['beta'])
    return np.einsum('tw,...wh->...th',profile(u),values)

def decode_motion(phase,brace,offset,coeff):
    # Project the weight-transfer component onto a monotone curve.
    # The upper-body channels remain free to lead, overshoot and settle.
    table=np.linspace(-1.28,1.14,121)
    y=lookup(table,brace,offset,coeff)
    z=np.clip(phase,table[0],table[-1])
    line={n:y[:,i] for i,n in enumerate(ELEMENTS)}
    u=line['travel']
    u=gaussian_filter1d(np.maximum.accumulate(u),2.3)
    a,b=np.interp([-.84,.66],table,u)
    line['travel']=np.clip((u-a)/max(.036,b-a),0.,1.)
    out={}
    for name,data in line.items():
        out[name]=PchipInterpolator(table,data)(z)
        out[name+'_early']=np.interp(-1.,table,data)
    return out
