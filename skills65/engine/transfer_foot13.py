"""I9 | Estimate free-foot timing from start and landing geometry.
Only the moving forefoot is eligible. The support and world path do
not move along with a change of swing speed.
"""
import os
from kin12 import *
from scipy.interpolate import PchipInterpolator
from functools import lru_cache
from types import SimpleNamespace as NS
from pathlib import Path
LEVELS=np.array([.10,.30,.50,.70,.90])
def central_marker(p,r,j):
    # Point near the ball of the foot. Less sensitive to heel-off.
    return p[j+1]+mv(r[j+1],V(.0,-T[j+1,1]+.002,.012))
def bursts(x,t,ground0,height=.0):
    h=1./np.median(np.diff(t))
    smooth0=smooth(x,.022*h)
    rate=length(flat(np.gradient(smooth0,t,axis=0)))
    sole=ground0[:,:,1].min(1)-height
    active=(rate>.534)|((rate>.239)&(sole>.018))
    idx=np.where(np.diff(np.r_[False,active,False].astype(int)))[0].reshape(-1,2)
    frames=[]
    for low,high in idx:
        if low<2 or high>len(t)-2 or not .141<=(high-low)/h<.93:continue
        pad=max(1,round(.047*h))
        m=max(low-pad,0);n=min(high+pad,len(t)-1)
        diff=(x[n]-x[m])*V(1.,.0,1.)
        length0=length(diff)
        if not .27<=length0<=1.88:continue
        u=diff/length0
        step=slice(m,n+1)
        z=(t[step]-t[m])/(t[n]-t[m])
        phase=dot(x[step]-x[m],u)/length0
        reg=smooth(phase,.014*h)
        if np.sum(np.maximum(.0,-np.diff(reg)))>.116:continue
        phase0=np.maximum.accumulate(phase)
        dist=length0
        stamps=np.interp(LEVELS,phase0,z)
        if np.min(np.diff(stamps))<.024:continue
        speed=rate[step].max()
        quiet=sole[step].max()
        if speed<1.19 or quiet<.011:continue
        frames.append(NS(m=m,n=n,low=low,high=high,duration=t[n]-t[m],region=step,
            response=stamps,axis=u,distance=dist,speed=speed,fraction=z,base=phase,
            peak=z[np.argmax(rate[step])],top=quiet,above=sole[step],minheight=sole[step].min()))
    return frames
def foot_terms(duration,length_m,turn,rate,level):
    d=np.clip((duration-.52)/.167,-1.457,1.84)
    stretch=np.clip((length_m-1.04)/.435,-1.958,2.)
    v=np.clip((rate-1.31)/.72,-1.8,1.88)
    arc=np.clip(np.abs(turn)/.92,.0,1.947)
    terms=[d*.0+1.]
    if level>=1:terms+=[d,stretch]
    if level>=2:terms+=[v,arc]
    if level>=3:terms+=[v*d,d*stretch,d**2,stretch**2,v*stretch,arc*stretch]
    return np.stack(np.broadcast_arrays(*terms),axis=-1)
def predict_progress(z,net,omega,rate):
    ctrl=foot_terms(z.duration,z.distance,omega,rate,int(net['mode']))@net['coef']
    ctrl=np.clip(ctrl,net['lo'],net['hi'])
    ctrl=np.maximum.accumulate(ctrl-.049*np.arange(len(ctrl)))+.049*np.arange(len(ctrl))
    knots=np.r_[-.244,.0,ctrl,1.,1.244]
    return PchipInterpolator(knots,np.r_[.0,.0,LEVELS,1.,1.])(z.fraction)
@lru_cache(2)
def timing(path=None):
    p=Path(path)if path else Path(os.environ['AM12_MODELS'])/'I9/swing.npz'
    with np.load(p,allow_pickle=False)as f:return {k:f[k]for k in f}
