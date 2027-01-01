"""Carry momentum across unequal tread spacing.
This acts before the lower body solve. Contact targets and their timestamps
remain the requested ones. The leg and hip solve is run against the result.
"""
import numpy as np
from kin12 import smooth,smoother
from dataclasses import dataclass

@dataclass
class EntryTuning:
    enter:float=0.
    span:float=.819
    centre:float=1.
    relax:float=0.
    advance:float=0.
    lift:float=0.
    push:float=0.

def drift_in(a,feet):
    q=getattr(a,'request',None)
    cfg=getattr(q,'entry',None)
    if not cfg or not cfg.enter or q.stride==1 or q.highest%2==0:return
    g=a.schedule;k=g['k']
    dts=g['times'];h=a.p.hz
    onset=np.where(k==0)[0][0]
    world=a.root[:,2]
    n1=(q.highest+1)//2
    which=onset+1+int(np.argmin(g['wide'][onset+1:onset+n1+1]))
    early,late=dts[which-1:which+1]
    dt=late-early
    if dt<=0:return
    # Phase-aware temporal smoothing on the weaker support only.
    # Preserve incoming velocity and the large move already underway.
    sigma=.5*(dt+q.period)*cfg.span
    ref=world.copy()
    if cfg.centre!=1.:
        ref=a.path[:,2]+cfg.centre*(world-a.path[:,2])
    desired=smooth(ref,h*sigma)
    left=early-.037+cfg.advance
    right=late+.046+cfg.advance
    ramp=smoother(a.t,left-2.02*sigma,left)*(1.-smoother(a.t,right,right+2.1*sigma))
    amp=cfg.enter*ramp
    if cfg.relax>0:
        # A very fast approach can already place part of the weight over the step.
        # Bound the alteration to a fraction of a tread.
        cap=q.tread*cfg.relax
        delta=cap*np.tanh((desired-ref)/cap)
    else:delta=desired-ref
    correction=amp*delta
    a.root=a.root.copy()
    a.root[:,2]+=correction
    a.path=a.path.copy()
    a.path[:,2]+=correction
    a.enter_shift=correction
    # The fast recovery from a shortened support can overdrive the knee.
    # Ease the free ankle in time, then let the floor and leg solve recheck it.
    if cfg.lift<=0.:return
    free=-g['foot'][which]
    for f in feet:
        if f['s']!=free:continue
        ph=a.passClock-k[which]
        movement=smoother(ph,-.916,-.466)*(1.-smoother(ph,.222,.524))
        if not np.any(movement):continue
        y=f['ank'][:,1]+a.groundY
        predicted=smooth(y,h*dt*cfg.lift)
        correction=predicted-y
        bias=np.gradient(y,a.t)*dt*cfg.push
        f['ank'][:,1]+=movement*(correction+bias)
