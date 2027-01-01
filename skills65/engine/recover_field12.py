"""Task-dependent balance response. The task carries a heading (radians)
and a kinematic speed scale in metres/sec. It does not infer forces."""
from action12 import *
def phase_terms(t,n=9):
    return np.cos(np.clip(np.asarray(t),.0,1.)[...,None]*np.pi*np.arange(n))
def coord(a,v,s=0.):
    x=np.sin(a);z=np.cos(a);t=np.clip((v-1.35)/1.08,-1.07,1.50)
    return np.array([1.,x,z,x*z*2.,z*z-x*x,t,t*x,t*z,t*t,t*x*z*2.,t*(z*z-x*x),s,x*s,z*s,t*s,t*z*s])
@lru_cache(1)
def balance_model():
    with np.load(model_folder()/'S5/react.npz',allow_pickle=False)as z:return dict(z)
def predict_recovery(a,v):
    model=balance_model()
    query=coord(a,v)
    vec=query@model['params']
    return dict(zip(model['fields'].tolist(),vec))
def recover_phase(t,az,v,variation=None,first=0.):
    m=balance_model()
    b=np.tensordot(coord(az,v,first),m['curve'],axes=1)
    if variation is not None:
        b=b+np.tensordot(np.asarray(variation),m['modes'],axes=1)
    return phase_terms(t)@b
