"""The local 11.3 registration predictor, evaluated in a batch.
Only the 17 body landmarks, seconds and pre-trained weights are inputs.
There is no query by action name, source ID, original frame or family.
"""
import os
from kin12 import *
from pathlib import Path
from functools import lru_cache
from types import SimpleNamespace as NS
from scipy.special import expit

POINTS=[0,2,4,6,7,8,10,11,12,13,14,15,16,17,18,19,20]
CONDITIONS=np.asarray([1,2,4,5,7,8,10,11,12,14,15,16])
LAGS=np.asarray([2,5,8])
@lru_cache(3)
def registration(file=None):
    if file is None:file=Path(os.environ['AM12_MODELS'])/'Join/registration.npz'
    with np.load(file,allow_pickle=False)as data:
        return {k:np.asarray(data[k])for k in data.files}
def pass_net(model,v):
    # 352 -> 224 with LayerNorm and three SiLU layers, then four outputs.
    # Preserve the trained residuals and epsilon of the JavaScript reader.
    x=np.asarray(v,dtype=np.float32)
    for k in range(4):
        y=x@model['w'+str(k)].T+model['b'+str(k)]
        if k==3:return y
        u=y-y.mean(-1,keepdims=True)
        u=u/np.sqrt((u*u).mean(-1,keepdims=True)+1.e-5)
        u=u*model['g'+str(k)]+model['t'+str(k)]
        x=u*expit(u)+(.38*x if k else .0)
def facing(pos):
    transverse=(pos[...,6,:]-pos[...,3,:])*.6+(pos[...,13,:]-pos[...,9,:])*.8
    return atan_h(transverse)
def descriptor(markers,j,s,hz=30,level=0):
    """An independent local frame and motion history on ONE side.
    For a nonmultiple of 30 Hz take the marker at exactly k/30 seconds.
    """
    p=np.asarray(markers)
    loc=np.atleast_1d(j).astype('i8')
    n=len(loc)
    at=p[loc]
    theta=facing(at)
    root=at[:,0]
    rotation=ry(-theta)
    # Input clock is in caller frames. Integer 30/60/90 Hz is exact.
    moment=loc[:,None]+s*LAGS*float(hz)/30.
    if moment.min()<-.00001 or moment.max()>len(p)-.99999:raise ValueError('short alignment history')
    moment=np.clip(moment,.0,len(p)-1)
    floor=np.floor(moment).astype('i8')
    after=np.minimum(floor+1,len(p)-1)
    if hz%30==0:near=p[floor]
    else:near=mix(p[floor],p[after],(moment-floor)[:,:,None,None])
    w=wrap(facing(near)-theta[:,None])*(30.*s/LAGS)
    body=mv(rotation[:,None],at-root[:,None])
    diff=near-at[:,None]
    vel=mv(rotation[:,None,None],diff)*(30.*s/LAGS)[None,:,None,None]
    rel=vel[:,:,CONDITIONS]-vel[:,:,0:1]
    y=(root[:,1]-level-.84)*2.8
    components=[2.4*body[:,CONDITIONS],rel/1.65,vel[:,:,0]*.62,.46*w,y]
    fx=np.column_stack([v.reshape(n,-1)for v in components]).clip(-5.,5.).astype('f4')
    v=.46*vel[:,0]+.39*vel[:,1]+.15*vel[:,2]
    omega=.48*w[:,0]+.32*w[:,1]+.20*w[:,2]
    return NS(fx=fx,o=root,h=theta,body=body,vel=v,omega=omega,idx=loc)
def select(d,i):
    return NS(**{k:v[i]for k,v in vars(d).items()})
def predict(model,a,b,g=3):
    g=np.broadcast_to(np.asarray(g),len(a.fx))
    desc=np.column_stack([a.fx,b.fx,(a.fx[:,:36]-b.fx[:,:36])*1.45,g/12.,3./g])
    phi=(g+1.)/30.
    weight=pass_net(model,desc)
    advance=np.clip(.5*(a.omega+b.omega)*phi,-1.65,1.65)
    v=.5*(a.vel[:,0]+mv(ry(advance),b.vel[:,0]))
    heading=advance+weight[:,2]*phi/.41
    d=(v+V(weight[:,0],0.,weight[:,1]))*phi[:,None];d[:,1]=0.
    return NS(displacement=d,turn=heading,match=weight[:,3],base=advance)
def contacts(body):
    p,r=fk(body,full=False)
    return np.stack([p[J[i]]for i in POINTS],axis=1)
