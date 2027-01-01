"""Data-conditioned recovery as the hands become free.
The estimate is a soft local preference in degrees, not a world-space path.
"""
import os
from kin12 import *
from pathlib import Path
from scipy.interpolate import PchipInterpolator
from functools import lru_cache
ELAPSED=np.asarray([.0,.134,.265,.399,.526,.662,.795,.93])
def elbow_terms(flex,level,depth,pitch,speed,variant):
    e=np.clip((flex-55.)/33.,-1.57,1.86)
    y=np.clip((level-.818)/.358,-2.18,1.88)
    d=np.clip((depth-.419)/.147,-1.74,1.93)
    a=np.clip((pitch-19.)/24.,-1.25,2.75)
    v=np.clip((speed-.68)/.763,-.86,2.)
    f=[e*.0+1.]
    if variant>=1:f+=[e]
    if variant>=2:f+=[y,d,a]
    if variant>=3:f+=[v,v*e,e*d,y*y]
    if variant>=4:f+=[a*a,e*e,d*d,v*e*e,y*a]
    return np.stack(np.broadcast_arrays(*f),axis=-1)
def decode_elbow(x,net):
    return np.clip(x@net['coef'],net['low'],net['high'])
def response(flex,level,depth,pitch,speed,t,net=None):
    if net is None:net=elbow_net()
    x=elbow_terms(flex,level,depth,pitch,speed,int(net['variant']))
    angles=decode_elbow(x,net)
    s=np.r_[flex,angles]
    return PchipInterpolator(ELAPSED,s)(np.clip(t,ELAPSED[0],ELAPSED[-1]))
@lru_cache(2)
def elbow_net(path=None):
    root=Path(path)if path else Path(os.environ['AM12_MODELS'])/'I9/recover.npz'
    with np.load(root,allow_pickle=False)as z:return {k:z[k]for k in z}
