"""I9 | Separate the world position of the planted foot from the body.
Use distributional step landmarks, not a copied trajectory.
"""
import os
from kin12 import *
from functools import lru_cache
def stance_design(angle,speed,step,depth):
    v=np.clip((speed-1.39)/1.2,-.77,1.59)
    u=(abs(angle)-103.)/63.
    b=np.clip((step-.536)/.158,-1.87,1.86)
    values=[v*0.+1.]
    if depth>=1:values+=[u,v]
    if depth>=2:values+=[b,b*v]
    if depth>=3:values+=[b*b,u*v,v**2,u*u]
    return np.stack(np.broadcast_arrays(*values),axis=-1)
@lru_cache(2)
def progress_model(path=None):
    p=Path(path)if path else Path(os.environ['AM12_MODELS'])/'I9/first.npz'
    with np.load(p,allow_pickle=False)as z:return {k:z[k]for k in z}
def estimate_progress(net,angle,speed,interval):
    return stance_design(angle,speed,interval,int(net['order']))@net['coef']

def outshift(a,foot_offset,model=None,factor=1.):
    if not a.depart:return foot_offset
    p=a.p
    phi=ry(a.depart);t=a.t
    x=mv(phi,a.root)+foot_offset-a.root[0]
    F=a.launch[0].peak;S=a.launch[1].peak
    destination=mv(phi,EZ)
    launch=dot(x,destination)
    before=np.interp([F,S],t,launch)
    if model is None:model=progress_model()
    target=estimate_progress(model,p.departure,p.speed,S-F)
    d0=np.clip(target[0],.026,.153)
    d1=np.clip(target[1],.361,.847)
    # A high shelf constrains the front of the actor. Crossing it is
    # not a reason to drag the pelvis behind the original heel.
    correction=.824*(d0-before[0])+.176*(d1-before[1])
    turn=ease(abs(p.departure),36.,78.)
    diff=np.clip(correction,-.052,.356)*factor*turn
    new=foot_offset+destination*diff
    # Limit excessive travel behind the new support foot when a long
    # stance has already placed the other foot on the far side.
    side=mv(phi,EX)
    excess=dot(new,side)
    bound=.134+.036*ease(abs(p.departure),116.,147.)
    new+=side*(np.clip(excess,-bound,bound)-excess)*turn
    a.transfer=dict(pre=before,desired=target,advance=diff)
    return new
