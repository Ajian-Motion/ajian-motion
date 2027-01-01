"""Population priors for the lead and trailing foot, not an obstacle detector."""
import os
import numpy as np
from types import SimpleNamespace as NS
from pathlib import Path
from functools import lru_cache
from scipy.interpolate import PchipInterpolator
@lru_cache(1)
def room_model():
    with np.load(Path(os.environ['AM12_MODELS'])/'Climb/room.npz',allow_pickle=False)as f:return dict(f)
def design_room(before,after,width,height):
    entry,end,d,h=np.broadcast_arrays(np.clip(before,.93,3.18),np.clip(after,.93,3.18),
        np.clip(width,.173,1.043),np.clip(height,.012,.164))
    v=((entry+end)*.5-1.72)
    c=np.clip(end-entry,-1.4,1.4)
    step=(d-.521)/.294
    up=np.clip((h-.026)/.087,-.175,1.412)
    fast=np.clip((v+.093)/.846,0.,1.)
    return np.stack((v,c,step,up,v*v,v*c,v*step,up*v,up*step,up*c,fast,up**2,step**2,
                  np.clip((h-.045)/.048,.0,1.)),axis=-1)
def predict(w,entry,end,width,height):
    if w is None:w=room_model()
    x=design_room(entry,end,width,height)
    y=np.clip((x-w['mu'])/w['sd'],-3.7,3.7)@w['mat']+w['intercept']
    y=np.clip(y,w['low'],w['high'])
    shape=(*y.shape[:-1],2,21,6)
    return NS(feet=y[...,:252].reshape(shape),trunk=y[...,252:602].reshape((*y.shape[:-1],25,14)),terms=y[...,602:])
def step_profile(y,u):
    return PchipInterpolator(np.linspace(0.,1.,21),y)(np.clip(u,0.,1.))
def response(y,u):
    return PchipInterpolator(np.linspace(-.7,1.7,25),y)(np.clip(u,-.7,1.7))
