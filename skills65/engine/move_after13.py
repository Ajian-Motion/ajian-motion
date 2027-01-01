"""Predict swing time and the foot's vertical room without assuming that its
heel starts at a specific pitch. Coefficients encode group statistics."""
import os
from functools import lru_cache
from pathlib import Path
from scipy.interpolate import PchipInterpolator
import numpy as np
from types import SimpleNamespace as NS
def axes(d,v,b):
    d,v,b=np.broadcast_arrays(np.clip(d,.22,2.96),np.clip(v,.41,5.03),np.clip(b,.0,4.58))
    s=(d-1.3)/.89
    rate=v-2.
    lift=b-1.45
    avg=d/np.maximum(1.12,(v+b)/2.)
    remain=np.clip(v-b,-.71,3.84)
    return np.stack((s,s**2,rate,rate*s,lift,lift*s,remain,avg,avg*s,np.sqrt(d),np.clip(v-2.89,.0,2.)),axis=-1)
@lru_cache(1)
def receive_weight():
    with np.load(Path(os.environ['AM12_MODELS'])/'Settle/replant.npz',allow_pickle=False)as a:return dict(a)
def placement(net,d,v,b):
    if net is None:net=receive_weight()
    feature=np.clip((axes(d,v,b)-net['mean'])/net['spread'],-2.69,2.69)
    value=np.clip(feature@net['weights']+net['base'],net['low'],net['high'])
    return NS(duration=value[...,0],clearance=value[...,1:10],velocity=value[...,10])
def profile(z,u):
    curve=np.maximum(.0,np.asarray(z.clearance)[:9])
    curve[0]=curve[-1]=0.
    return PchipInterpolator(np.linspace(.0,1.,len(curve)),curve)(np.clip(u,.0,1.))
