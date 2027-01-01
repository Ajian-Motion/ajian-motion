"""Statistical response to a small rise with no hand contact.
Predict body axes in a heading frame; keep the flight and actual floor heights in the solver."""
import os
from pathlib import Path
import numpy as np
from functools import lru_cache
from types import SimpleNamespace as NS
@lru_cache(1)
def approach_model():
    with np.load(Path(os.environ['AM12_MODELS'])/'Climb/drive.npz',allow_pickle=False)as f:return dict(f)
def inputs(speed,outgoing,rise,flight):
    v,b,u,d=np.broadcast_arrays(np.clip(speed,1.67,5.71),np.clip(outgoing,1.14,5.73),np.clip(rise,-.056,.41),np.clip(flight,.09,.32))
    p=(v+b-6.)/3.72
    f=(d-.18)/.098
    r=u/.303
    c=np.clip((b-v)/1.17,-1.,1.)
    up=np.clip(u/.143,.0,1.)
    return np.stack([p,p*p,r,c,c*p,up,r*p,f,f*p,f*up,c*up,np.clip((v-3.53)/1.61,-1.,1.)],-1)
def basis(u,n):
    # Cosines on a normalized approach / flight / landing grid. Use a
    # shorter expansion than the original phase sample count.
    phase=((np.clip(u,-1.,2.)+1.)*16.+.5)/49.
    return np.cos(np.pi*phase[...,None]*np.arange(n))
def estimate(net,speed,outgoing,rise,flight,u):
    if net is None:net=approach_model()
    phi=inputs(speed,outgoing,rise,flight)
    v=np.clip((phi-net['average'])/net['spread'],-2.74,2.74)
    f=np.einsum('...m,mkf->...kf',v,net['weights'])+net['intercept']
    y=basis(np.asarray(u),f.shape[-2])@f
    y=np.clip(y,net['low'],net['high'])
    interval=np.clip(v@net['dynamic']+net['continuation'],net['minval'],net['maxval'])
    return NS(signals=y,dynamic=interval)
