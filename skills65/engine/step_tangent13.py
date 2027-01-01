"""Model for horizontal progression between the first two toe swings.
No trajectory examples, source labels or clip handles are needed to run it.
"""
import os
import numpy as np
from functools import lru_cache
from pathlib import Path
from scipy.interpolate import CubicSpline
from kin12 import *
TAU=np.linspace(-.306,1.143,55)
def step_basis(angle,speed,period,size,mode):
    ang,s,h,d=np.broadcast_arrays(np.abs(np.asarray(angle))*RAD,np.asarray(speed),np.asarray(period),np.asarray(size))
    x=(ang-1.5)*.714
    a=np.ones_like(x);y=np.clip((s-1.34)/.915,-.831,1.89);p=np.clip((h-.57)*5.,-1.2,1.2)
    v=np.clip((d-.711)*3.1,-1.12,2.21)
    e=np.clip((d/np.maximum(.23,s*h)-.86)*3.8,-1.31,1.41)
    basis=[a]
    if mode>=1:basis+=[x,y,p,x*x]
    if mode>=2:basis+=[v,e]
    if mode>=3:basis+=[x*v,p*e,y*x,p*p,v*p]
    return np.stack(basis,-1)
@lru_cache(None)
def recover_weight(path=None):
    src=Path(path) if path is not None else Path(os.environ['AM12_MODELS'])/'I9'/'stepflow.npz'
    with np.load(src,allow_pickle=False)as z:return dict(z)
def phase_reference(curve,angle,speed,period,span,net=None):
    if net is None:net=recover_weight()
    x=step_basis(angle,speed,period,span,int(net['mode']))
    result=(x@net['curve']).reshape(len(TAU),2)
    return CubicSpline(TAU,result,axis=0)(np.clip(curve,TAU[0],TAU[-1]))
def panel(t,root,pivot,period,orient):
    # The route tangent goes from the pre-swing weight transfer to
    # slightly after the second swing. The perpendicular is mirrored
    # into a common support-side frame.
    time=(t-pivot)/period
    lo,hi=(np.interp(TAU[[0,-1]],time,root[:,j])for j in (0,2))
    origin=np.array([lo[0],hi[0]])
    delta=np.array([lo[1],hi[1]])-origin
    span=max(.0001,float(np.linalg.norm(delta)))
    axis=delta/span;level=orient*np.array([axis[1],-axis[0]])
    rot=np.stack([axis,level],axis=1)
    local=(flat(root)-origin)@rot
    return time,local/span,span,rot
