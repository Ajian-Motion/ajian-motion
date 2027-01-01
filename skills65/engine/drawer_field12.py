"""Slide, gaze and torso response for a movable drawer. No footage at runtime."""
from phase12 import *
from types import SimpleNamespace
def height_row(h):
    a=float(np.clip((float(h)-.824)/.364,-1.4,1.14))
    return np.array([1.,a,a*a])
@lru_cache(1)
def drawer_law():
    with np.load(model_folder()/'I4/slide.npz',allow_pickle=False)as f:return dict(f)
def estimate_pull(u,height,depth):
    table=drawer_law()
    b=height_row(height)
    shape=np.tensordot(b,table['body'],axes=1)
    n=table['grid']
    v=PchipInterpolator(n,shape,axis=0)(np.clip(u,n[0],n[-1]))
    # Integrate a positive speed of the sliding guide. Hold exactly at
    # both physical endpoints without stopping the other shoulder.
    c=np.tensordot(b,table['travel'],axes=1)
    a=table['step']
    motion=np.cumsum(np.maximum(0.,c))
    x=np.r_[0.,motion/motion[-1]]
    w=PchipInterpolator(a,x)(np.clip(u,.0,1.))
    duration=float(np.clip(b@table['duration']+.96*(depth-.267),.363,.697))
    return SimpleNamespace(**dict(zip(table['keys'].tolist(),v.T)),span=duration,progress=w)

