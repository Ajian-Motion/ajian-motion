"""Conditional AC02 running-foot clearance. Displacement, contact speed
and direction of vertical travel determine a lower envelope. Neither
source clip names nor poses are stored in the learned field.
"""
import os
from kin12 import *
from functools import lru_cache
from pathlib import Path
from scipy.special import expit

KNOTS=np.array([.0,.31,.68,1.1,1.55,2.2,3.19,4.4,5.84,7.48,9.6,12.4])
def basis1(x,knots=KNOTS):
    v=np.clip(np.asarray(x),knots[0],knots[-1])
    ix=np.clip(np.searchsorted(knots,v),1,len(knots)-1)
    b=np.arange(len(v))
    t=(v-knots[ix-1])/(knots[ix]-knots[ix-1])
    a=np.zeros((len(v),len(knots)))
    a[b,ix-1]=1.-t
    a[b,ix]=t
    return a
def features_foot(speed,advance,vert,variant):
    base=basis1(advance)
    if variant==0:return base
    falling=expit(-np.asarray(vert)/.186)
    weight=falling[:,None]
    directed=np.hstack([base*(1.-weight),base*weight])
    if variant==1:return directed
    tempo=np.clip((np.asarray(speed)-3.74)/1.92,-1.25,1.25)
    if variant==2:return np.hstack([directed,tempo[:,None]*base])
    return np.hstack([directed,tempo[:,None]*directed])

def infer_foot(net,speed,advance,vert):
    u=features_foot(speed,advance,vert,int(net['version']))
    y=u@net['coef']
    return y*.001
@lru_cache(3)
def trained(path=None):
    p=Path(path)if path else Path(os.environ['AM12_MODELS'])/'Join/sole.npz'
    with np.load(p,allow_pickle=False)as f:
        assert np.array_equal(f['knots'],KNOTS)
        return dict(coef=f['coef'],version=int(f['version']))
def observe(points,root,t,h):
    v=np.gradient(smooth(root,h*.091),t,axis=0)
    v[:,1]=0.
    speed=length(v)
    axis=unit(v)
    vy=points[:,:,1]
    ht=vy.min(1)
    f=np.gradient(smooth(points,h*.019),t,axis=0)
    closest=vy-ht[:,None]
    weight=np.exp(-closest/.005)
    weight/=weight.sum(1,keepdims=True)
    rate=np.sum(f*weight[:,:,None],axis=1)
    return speed,dot(rate,axis),rate[:,1],ht
