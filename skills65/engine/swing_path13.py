"""A phase profile of the first foot which rolls off after taking weight."""
import os
from pathlib import Path
from functools import lru_cache
import numpy as np
from scipy.interpolate import PchipInterpolator
COUNT=17
def features(distance,period,enter,end,start,finish):
    distance,dt,p1,p2,h0,h1=np.broadcast_arrays(distance,period,enter,end,start,finish)
    v=(p1-2.)/1.62
    coast=(p2-p1+.6)/1.21
    a=(distance-1.1)/.75
    b=(dt-.417)/.111
    c=(h0-.124)/.057
    e=(h1-.088)/.026
    mean=(distance/np.maximum(.14,dt)-2.672)/2.41
    return np.clip(np.stack([a,b,v,coast,c,e,mean,v*b,mean*b,mean*c,c*e,a*a,v*v,coast*mean],axis=-1),-3.,3.)
@lru_cache(1)
def model():
    with np.load(Path(os.environ['AM12_MODELS'])/'Settle/swing.npz',allow_pickle=False)as f:return dict(f)
def predict(net,*args):
    x=features(*args)
    y=np.clip((x-net['mean'])/net['sd'],-3.15,3.15)@net['w']+net['base']
    return np.clip(y,net['lo'],net['hi']).reshape((*x.shape[:-1],COUNT,5))
def swing(u,terms,params=None):
    net=model()if params is None else params
    a=predict(net,*terms)
    a[:,0]=np.maximum.accumulate(np.clip(a[:,0],.0,1.))
    a[0,:3]=0.
    a[-1,:3]=[1.,0.,0.]
    return PchipInterpolator(np.linspace(0.,1.,COUNT),a)(np.clip(u,.0,1.))
