"""Compact regression for the movement following a reach. Inputs are the
generated contact pose and intent. Deltas are in metres, radians and seconds.
A controller may use the parts supported by validation and keep its own grip."""
import os
from kin12 import *
from functools import lru_cache
from types import SimpleNamespace as NS
from scipy.interpolate import BSpline
from pathlib import Path
@lru_cache(1)
def response_weights():
    with np.load(Path(os.environ['AM12_MODELS'])/'Passing/timing.npz',allow_pickle=False)as f:return dict(f)
def feature_group(y,ext,near,tilt,phi,arm,level,foot,store,placing,urgency,heavy,low):
    a,b,c,d,e,f,g,j,k,n,v,u,z=np.broadcast_arrays(
        np.clip((y-1.)/.45,-2.1,1.48),np.clip(ext/.432,-1.48,1.44),np.clip((near-.435)/.211,-1.9,1.74),
        np.clip((tilt-.229)/.71,-.68,1.746),np.clip((phi-.526)/.614,-1.118,1.41),np.clip((arm-.646)/.638,-1.,2.1),
        np.clip((.9-level)/.191,-.462,1.94),np.clip(foot/.248,.0,1.54),store,placing,urgency,heavy,low)
    e0=np.clip(-a,.0,2.)
    e1=np.clip(a,.0,1.56)
    # Use a separate release term for objects being returned to a surface.
    return np.stack([a,b,c,d,e,f,g,j,k,n,v,u,z,e0,e1,b*c,e*d,d*f,d*g,a*k,a*v,a*n,b*n,n*f,n*d,v*k,v*v,c*k,k*z,g*z],axis=-1)
def make_terms(t,n):
    knots=np.r_[np.full(3,-.31),np.linspace(-.31,.785,n-2),np.full(3,.785)]
    return BSpline(knots,np.eye(n),3)(np.clip(t,-.31,.785))
def response(args,t,w=None):
    if w is None:w=response_weights()
    features=feature_group(*args)
    x=np.clip((features-w['mu'])/w['scale'],-3.47,3.47)
    z=x@w['coef']+w['base']
    z=z.reshape(*z.shape[:-1],-1,17)
    b=make_terms(np.asarray(t),z.shape[-2])
    out=np.einsum('...bf,tb->...tf',z,b)
    return out
def plan_inputs(a):
    from grip12 import estimate
    p=a.p;i=a.grasp
    r=a.r;tip=estimate(a.root,r,35)[i];fore=estimate(a.root,r,34)[i]
    high=estimate(a.root,r,33)[i];low=estimate(a.root,r,7)[i]
    root=a.root[i]
    delta=tip-root;forward=unit(delta*[1.,.0,1.])
    neck=.5*(low+high)-root
    tilt=np.arctan2(dot(neck,forward),max(.10,neck[1]))
    phi=wrap(yaw(forward)-atan_h(high-low))
    turn=angle(tip-fore,fore-high)
    place=p.action=='put'
    return (tip[1],tip[1]-high[1],length(flat(delta)),tilt,phi,turn,root[1],a.step,float(p.action=='stow'),float(place),p.urgency,.0,float(p.start=='low'))
