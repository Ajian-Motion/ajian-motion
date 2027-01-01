"""Gait-specific load response. Estimate step angle directly from relative
ankle depth and speed. Starting or turning in place uses the support model."""
from action12 import *
def ankle_angle(relative,hz):
    d=smooth(relative,.062*hz)
    v=np.gradient(d)*hz
    return np.arctan2(-v/5.22,d),np.hypot(v/5.22,d)
def frame_basis(v):
    return np.column_stack([np.ones(len(v)),np.sin(v),np.cos(v),np.sin(v*2.),np.cos(v*2.)])
@lru_cache(maxsize=1)
def load_gait():
    with np.load(model_folder()/'I3/burden.npz',allow_pickle=False)as z:
        return z['speed'],z['coef']
def gait_support(a):
    z=a.zero
    if not a.p.travel:return SimpleNamespace(w=z,tip=z,roll=z,sway=z,knee=z,height=z)
    h=a.h;hz=a.hz
    fore=mv(ry(h),EZ)
    v=smooth(dot(np.gradient(a.before[:,:3],axis=0),fore)*hz,hz*.136)
    y=dot(a.feet[1]['ank']-a.feet[0]['ank'],fore)
    u,amplitude=ankle_angle(y,hz)
    sp,co=load_gait()
    x=frame_basis(u)
    vout=combine(x@co[0],x@co[1],ease(v,sp[0],sp[1]))
    w=smooth(ease(amplitude,.01,.184)*ease(v,.072,.569),.092*hz)*a.weight*a.load
    y=smooth(vout,.033*hz)
    return SimpleNamespace(w=w,tip=y[:,0],roll=y[:,1],sway=y[:,2],knee=y[:,3],height=y[:,4])

