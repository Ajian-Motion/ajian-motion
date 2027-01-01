"""Compact activity models for airborne motion. Coefficients are population
statistics in a continuous contact-centred basis, never individual motions.
"""
from phase12 import *
def conditioning(mode,speed,drop,height):
    # Positive drop = lower landing. Stylized jumps use the same mechanics
    # with a rescaled impulse; do not extrapolate measured styles indefinitely.
    def C(x):return np.clip(x,-1.45,1.45)
    if mode=='spring':
        features=[1.,C((height-.18)/.115)]
    elif mode=='stride':
        features=[1.,C((speed-3.78)/1.24),C((height-.295)/.139)]
    else:
        features=[1.,C((speed-1.8)/1.57),C((drop-1.11)/.762)]
    return np.stack(np.broadcast_arrays(*features),-1)
def land_features(speed,fall):
    v=np.clip((speed-2.)/2.,-1.,1.35);z=np.clip((fall-2.)/2.,-.89,1.72)
    return np.stack(np.broadcast_arrays(np.ones_like(z),z,v,v*z,v*v,z*z),axis=-1)
@lru_cache(1)
def air_weights():
    with np.load(model_folder()/'S1/launch.npz',allow_pickle=False)as pack:return dict(pack)
def landing(speed,fall):
    z=air_weights();v=land_features(speed,fall)@z['landing']
    return dict(zip(z['landing_keys'].tolist(),v))
def dct(t,n):
    t=np.asarray(t)
    phase=((np.clip(t,-1.,2.)+1.)*40.+.5)/121.
    return np.cos(PI*phase[...,None]*np.arange(n))
def lift(mode,u,velocity,drop,height):
    z=air_weights()
    vec=conditioning(mode,velocity,drop,height)
    coeff=np.einsum('m,mhk->hk',vec,z['b_'+mode])
    sig=dct(u,coeff.shape[0])@coeff
    return dict(zip(z['keys_'+mode].tolist(),sig.T))
