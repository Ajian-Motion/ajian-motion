"""Knee orientation relative to the ankle in a side step off a high seat."""
import os
import numpy as np
from functools import lru_cache
from pathlib import Path
def pole_features(p,face,angle,role,phase,n):
    t=np.clip(phase,-.93,1.09)
    x=np.clip(p[:,0]/.152,-1.7,1.81)
    y=np.clip((p[:,1]+.65)/.219,-1.42,1.31)
    z=np.clip(p[:,2]/.252,-1.31,1.41)
    f=np.clip(face/1.17,-1.31,1.26)
    a=np.clip((angle-86.)/31.,-1.31,1.26)
    one=np.ones_like(x)
    h=one*role
    values=[one,f,x,y,z,h]
    if n>=2:values+=[t,t*t,h*t,h*f,h*x,h*y,z*f,y*f]
    if n>=3:values+=[a*one,h*a,t**3,h*t*t,t*z,t*x,t*f,f*x,f*f,x*z,y*z]
    if n>=4:values+=[x**2,y*y,z**2,a*f,a*t,a*z,a*x,y*x,h*t*t*t,y*t,z*h]
    return np.stack(values,-1)
@lru_cache(None)
def pole_model(path=None):
    target=Path(path) if path else Path(os.environ['AM12_MODELS'])/'I5/knee_pole.npz'
    with np.load(target,allow_pickle=False)as b:return dict(b)
def estimate_pole(p,face,angle,role,phase,model=None):
    m=model if model is not None else pole_model()
    x=pole_features(p,face,angle,role,phase,int(m['degree']))
    return x@m['coefs']
