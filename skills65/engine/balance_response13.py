"""Predict free arm directions from the two feet, pelvis, trunk and head.
Mirrored coordinates let either arm serve as the balance arm.
No arm or hand observation is used to predict that arm.
"""
import os
from kin12 import *
from functools import lru_cache
from pathlib import Path
def direction(p):
    lateral=flat(.53*unit(p[83]-p[69])+.47*unit(p[33]-p[7]))
    lateral=unit(lateral)
    return np.unwrap(np.arctan2(-lateral[:,1],lateral[:,0]))
def prepare(p,t,sign,axis=None):
    h=1./np.median(np.diff(t))
    yaw0=direction(p)if axis is None else axis
    basis=ry(-yaw0)
    side=np.array((sign,1.,1.))
    def heading(v):return mv(basis,v)*side
    def vel(y):return np.gradient(smooth(y,.051*h),t,axis=0)
    kin=heading(vel(p[1]))
    speed=length(flat(kin))
    head=heading(unit(p[5]-p[1]))
    bent=heading(unit(p[3]-p[1]))
    move=heading(vel(p[5]-p[1]))
    impulse=heading(vel(vel(p[1])))
    sh=heading(unit(p[33]-p[7]))*sign
    waist=heading(unit(p[83]-p[69]))*sign
    foot=heading(p[85]-p[71])*sign
    leg=heading(p[84]-p[70])*sign
    support=heading(.5*(p[85]+p[71])-p[1])
    support[:,1]*=-1.
    posture=heading(.5*(p[84]+p[70])-p[1])
    velocity=vel(foot)
    basic=np.column_stack([head[:,[0,2]],bent[:,[0,2]],move,kin,impulse,sh[:,1:],waist[:,1:],
       foot,leg,support,posture,velocity,vel(yaw0)*sign])
    basic=smooth(basic,h*.019)
    # Context fits an offline animation generator. Time offsets are in
    # seconds so sampling the same motion at 30 or 90 fps gives similar input.
    relevant=[0,1,4,6,7,8,9,13,14,17,18,19,23,24,25,32]
    history=basic[:,relevant]
    def sample(dt):
        loc=np.clip((t+dt-t[0])*h,0,len(t)-1)
        i=np.minimum(len(t)-2,np.floor(loc).astype(int))
        return mix(history[i],history[i+1],(loc-i)[:,None])
    return np.column_stack([basic,sample(-.215),sample(-.108),sample(.126),sample(.279)])
def outcome(p,s,axis):
    rel=ry(-axis)
    sign=np.array([s,1.,1.])
    j=7 if s<0 else 33
    return np.column_stack([mv(rel,unit(p[k+1]-p[k]))*sign for k in (j,j+1)])
@lru_cache(1)
def load_net():
    with np.load(Path(os.environ['AM12_MODELS'])/'Settle/free_arm.npz',allow_pickle=False)as src:return dict(src)
def decode(x,w):
    xn=(x-w['mean'])/w['sd']
    y=np.clip(xn,-3.22,3.22)
    for j in range(int(w['layers'])):
        y=y@w['W'+str(j)]+w['b'+str(j)]
        if j+1<int(w['layers']):y=np.tanh(y)
    y=y*w['ty']+w['my']
    return np.column_stack([unit(y[:,:3]),unit(y[:,3:])])
def infer(p,t,w=None):
    axis=direction(p)
    if w is None:w=load_net()
    features=[prepare(p,t,s,axis)for s in [-1,1]]
    values=np.split(decode(np.vstack(features),w),2)
    result={}
    for s,y in zip([-1,1],values):
        f=np.column_stack([mv(ry(axis),v*[s,1.,1.])for v in (y[:,:3],y[:,3:])])
        result[s]=f
    return result
