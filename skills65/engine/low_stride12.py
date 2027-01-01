"""Analytic low stride query in metres. Harmonic coefficients encode
task averages and residual variation, without storing time samples."""
from lower_field12 import *
@lru_cache(1)
def stride_fit():
    with np.load(model_folder()/'S6/cycle.npz',allow_pickle=False)as f:return dict(f)
def low_vector(speed,height):
    v=np.clip((np.asarray(speed)-1.47)/.611,-1.61,1.433)
    d=np.clip((.648-np.asarray(height))/.135,-.583,1.317)
    return np.stack(np.broadcast_arrays(1.,v,d,v*d,v**2),axis=-1)
def wave_basis(u,n=5):
    q=np.asarray(u)[...,None]*np.arange(1.,n+1.)*2.*PI
    return np.concatenate([np.ones_like(q[...,:1]),np.sin(q),np.cos(q)],axis=-1)
def stride_period(v,level):
    p=stride_fit();d=low_vector(v,level)@p['timing']
    return limit(d,.79,min(1.436,1.664/max(.39,v)),.041)
def low_stride(phase,speed,level,style=None):
    m=stride_fit();q=low_vector(speed,level)
    b=np.tensordot(q,m['shape'],axes=1)
    if style is not None:b+=np.tensordot(style,m['modes'],axes=1)
    y=wave_basis(phase)
    return np.einsum('...i,...ik->...k',y,b)

