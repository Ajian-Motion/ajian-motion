"""Predict upper limb coordination conditional on each arm before a step.
Wrist direction and elbow bend are independent observables. Do not shorten the
arm by mixing endpoints. The visible proportions belong to the character."""
import os
from kin12 import *
from scipy.interpolate import PchipInterpolator
from pathlib import Path
from functools import lru_cache
@lru_cache(1)
def arrival_params():
    with np.load(Path(os.environ['AM12_MODELS'])/'Climb/arrival.npz',allow_pickle=False)as f:return dict(f)
def arm_components(raw):
    # (outward, elevation along +Y, forward, elbow bend), for lead and trailing sides
    z=raw.reshape(*raw.shape[:-1],2,4)
    pitch=np.arctan2(z[...,2],np.maximum(.142,-z[...,1]))
    spread=np.arcsin(np.clip(unit(z[...,:3])[...,0],-.94,.94))
    elbow=z[...,3]
    return np.stack((pitch,spread,elbow),axis=-1)
def design_arm(entry,end,space,up,period,init):
    # Inputs of the offline generator are limited on purpose. No future arm samples.
    v=np.clip(.5*(entry+end)-1.731,-.847,1.341)
    c=np.clip(end-entry,-1.1,1.1)
    d=np.clip((space-.561)/.278,-1.7,1.82)
    h=np.clip((up-.028)/.052,-.384,2.12)
    r=np.clip((period-.301)/.126,-1.45,2.08)
    drive=np.clip((v+.016)*1.61,-.26,1.3)
    base=np.stack([v,c,d,h,r,v*h,drive,r*r,v*v,d*h,h*r],-1)
    a=init[...,0,:,:];b=init[...,1,:,:];dv=(b-a)
    mean=.5*(a+b)
    both=(mean[...,0,:]+mean[...,1,:])*.5
    diff=(mean[...,0,:]-mean[...,1,:])*.5
    rate=.5*(dv[...,0,:]-dv[...,1,:])
    change=.5*(dv[...,0,:]+dv[...,1,:])
    return np.concatenate([base,both,diff,rate,change,diff*v[...,None],diff*r[...,None],
        rate*v[...,None],rate*r[...,None],both*v[...,None],both*c[...,None]],-1)
def arrival(w,entry,end,space,up,period,init):
    if w is None:w=arrival_params()
    src=design_arm(entry,end,space,up,period,init)
    val=np.clip((src-w['mu'])/w['sd'],-3.63,3.63)@w['matrix']+w['base']
    val=np.clip(val,w['low'],w['high'])
    return val.reshape(*val.shape[:-1],25,2,3)
def arm_input(x,a):
    # Reproduce the local frame used in training, and mirror the leading side.
    p,r=fk(x,False)
    t=a.t;q=a.q
    delta=.55*unit(p[33]-p[7])+.45*unit(p[83]-p[69])
    fwd=smooth(np.unwrap(atan_h(delta)),.171*q.hz)
    back=ry(-fwd)
    front,rear=a.foot
    period=rear.at-front.at
    u=(a.t-front.at)/period
    side=1. if front.j==85 else -1.
    order=[(1.,33),(-1.,7)]
    if side<.0:order.reverse()
    g=[]
    for s,j in order:
        d=mv(back,p[j+2]-p[j])
        e=angle(p[j+1]-p[j],p[j+2]-p[j+1])
        g.append(np.column_stack((d[:,0]*s,d[:,1],d[:,2],e)))
    coords=arm_components(np.column_stack(g))
    start=PchipInterpolator(u,coords)(np.clip([-.68,-.45],u.min(),u.max()))
    r=a.ground;v=a.mover.v[a.mover.window]
    v0=v[r.before.load];v1=v[r.after.load]
    d=r.fromEdge+r.toEdge+q.width
    return NS(init=start,arm=coords,u=u,period=period,order=order,fwd=fwd,
        args=(v0,v1,d,q.high+q.clearance*.31,period,start))
from types import SimpleNamespace as NS
