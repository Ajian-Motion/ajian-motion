"""Slow coordination residuals and alternating face-turn events."""
import numpy as np
from pathlib import Path
from functools import lru_cache
from tide import TAU,unit_vec,ease,GAINS,W
@lru_cache(None)
def params(name):
    with np.load(W/(name+'.npz'),allow_pickle=False)as f:return dict(f.items())
def basis1(u,order=3):
    t=u[:,None]*TAU*np.arange(1,order+1)[None]
    return np.column_stack([np.ones(len(t)),np.cos(t),np.sin(t)])
def subphase(u,breath,pace):
    b=np.broadcast_to(np.asarray(breath,float),u.shape)
    h=np.broadcast_to(np.asarray(pace,float),u.shape)
    e=basis1(u*.79,3)
    return np.concatenate([e,e*b[:,None],e*((h-.68)/.22)[:,None]],axis=1)
def pulse(phase,rate,interval,lead=1):
    """One gate per recovery; output continuous corrections even for a
    changing stroke rate. The interval counts individual arm recoveries."""
    ref=params('air')
    early=np.floor((phase-.125)*2.).astype(int)
    n=len(phase)
    total=np.zeros(n);dy=np.zeros((n,7,3))
    for j in [early,early+1]:
        sign=2*(j%2)-1
        u=(phase-(.125+.5*j))*2
        # Both windows meet at zero slope. Avoid restarting a face turn at
        # the arm-stroke boundary and do not force every stroke to breathe.
        w=ease(1.-np.clip((np.abs(u)-.28)/.44,0.,1.))
        on=((j-lead)%max(interval,1)==0).astype(float) if interval>0 else np.zeros(n)
        x=subphase(u,on,rate)
        off=subphase(u,ref['base'],rate)
        delta=((x-off)@ref['reg']).reshape(n,7,3)
        l=sign<0
        delta[l,:,0]*=-1;delta[l,2:4]*=-1
        total+=w
        dy+=w[:,None,None]*delta
    return dy/np.maximum(1.e-6,total[:,None,None])
def variation(kind,phase,seed):
    model=params('rhythm')
    if kind not in model:return 0.
    coef=model[kind]
    # Fixed smooth analytic signals make the same seed reproducible,
    # independent of frame count, playback length and renderer order.
    rng=np.random.default_rng(int(seed));r=len(coef)
    a=rng.uniform(-np.pi,np.pi,size=r)
    b=rng.uniform(-np.pi,np.pi,size=r)
    periods=rng.uniform(1.75,4.4,size=r)
    w=phase[:,None]*TAU/periods
    z=np.sin(w+a)+.42*np.sin(w*.728+b)
    residual=np.einsum('nm,mhvd,nh->nvd',z,coef,basis1(phase))
    return residual/GAINS[None,:,None]
def animate_detail(kind,y,phase,rate,seed,amount,interval=3,lead=1,bias=1.):
    y=np.copy(y)
    if amount:
        residual=variation(kind,phase,seed)
        y+=residual*float(amount)
    if kind=='crawl' and interval is not None:
        b=pulse(phase,rate,int(interval),int(lead))
        g=np.array([.47,.60,.71,.44,.60,.81,1.02])
        y[:,:7]+=b*g[None,:,None]*np.asarray(bias)[...,None,None]
    y[:,1:]=unit_vec(y[:,1:])
    return y
