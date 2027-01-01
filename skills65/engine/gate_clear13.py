"""Align the last approach swing with the passing leg before turning side-on.

At the pass, the hips and shoulder girdle are already preparing for the next
action. Turning the swing knee into the new heading too early closes the thighs.
Use the leg's free rotation about the hip–ankle line, with the two planted foot
frames and the running time left intact.
"""
import os
import numpy as np
from pathlib import Path
from functools import lru_cache
from kin12 import *
from shelter7 import Shelter,shelter
from knee_signal13 import estimate
@lru_cache(1)
def width_net():
    with np.load(Path(os.environ['AM12_MODELS'])/'EntryGate/passing.npz',allow_pickle=False)as data:return dict(data)
def angular_pass(p,t,v0,j,side):
    hip=p[j];ankle=p[j+2]
    d=unit(ankle-hip)
    a=p[j+1]-hip
    u=a-dot(a,d)[:,None]*d
    sign=1. if np.interp(v0,t,dot(cross(d,u),side))>=0 else -1.
    return d*sign,u
def passage(x,a,choice=2,net=None):
    t=a.relative;h=a.p.hz
    if not a.p.speed:return None
    p,r=fk(x)
    s=1 if a.p.left else -1
    j=83 if s>0 else 69
    k=152-j
    early,late=a.contacts[0][1:]
    gait=(t>early)&(t<late)
    z=smooth(p[1],h*.052)
    vel=np.gradient(z,t,axis=0);vel[:,1]=.0
    speed=length(vel)
    fore=unit(vel)
    df=p[j+2]-p[k+2]
    rel=dot(df,fore)
    i=np.flatnonzero((rel[:-1]<=.0)&(rel[1:]>.0)&gait[1:])
    if not len(i):return None
    i=int(i[-1])
    ti=t[i]-rel[i]/max((rel[i+1]-rel[i])*h,.01)
    fwd=unit(vel[i]+(vel[i+1]-vel[i])*((ti-t[i])*h))
    side=s*cross(EY,fwd)
    width=dot(p[j+1]-p[k+1],side)
    def at(y,d=.0):return float(np.interp(ti+d,t,y))
    widen=at(width)
    axes=[angular_pass(p,t,ti,j,side),angular_pass(p,t,ti,k,-side)]
    h0=at(p[1][:,1])
    ankle=at(dot(df,side))
    arm=at(p[j+2][:,1]-p[k+2][:,1])
    travelling=at(speed)
    in_h=np.unwrap(atan_h(p[83]-p[69]))
    facing=s*wrap(at(in_h)-yaw(fwd))/RAD
    turn=s*(at(in_h,.156)-at(in_h,-.162))/RAD
    inputs=(travelling,ankle,arm,h0,facing,turn,at(speed,.148)-at(speed,-.155))
    predicted=None
    target=.117
    if choice>1:
        predicted=estimate(net if net is not None else width_net(),*inputs)
        # Do not force a generic predicted separation through an already sound pass.
        gain=1.-smoother(widen,.047,.137)
        target+=gain*np.clip(.82*predicted[1]+.18*predicted[3]-.117,.0,.075)
    if choice>=6:
        # Reduce the projected target when the ankle path leaves
        # less room than the examples. Keep low protective steps compact.
        max_w=np.clip(.09+.521*ankle,.119,.164)
        target=min(target,max_w)
        if a.low and widen>.064:target=min(target,widen+.32*max(0.,.121-widen))
    if widen>=target or ankle<-.02 or travelling<.72:return None
    need=target-widen
    # Use the knee lever arms at the current amount of flexion. A leg close
    # to full extension cannot respond by turning as far as a bent leg.
    def local(z):return (z[i]*(t[i+1]-ti)+z[i+1]*(ti-t[i]))*h
    sw=local(axes[0][1])
    axis=local(axes[0][0])
    desired_pole=0. if predicted is None else float(predicted[4])*RAD
    current_pole=np.arctan2(dot(sw,side),dot(sw,fwd))
    share=.689 if choice<3 else .747
    choices=[(d0,vector,m)for (d0,vector),m in zip(axes,(side,-side))]
    change=np.zeros(2)
    for _ in range(5):
        gradients=[];gained=.0
        for num,(dv,u,m)in enumerate(choices):
            vu=mv(expv(local(dv)*change[num]),local(u))
            gradients.append(float(dot(cross(local(dv),vu),m)))
            gained+=float(dot(vu-local(u),m))
        jac=np.maximum(.0,np.asarray(gradients))
        direction=jac*np.array([share,1.-share])
        # Redistribute onto the other leg if a rotational limit is met.
        cap=np.array([.606,.326])
        if choice==3 and predicted is not None:
            opt=np.clip(wrap(desired_pole-current_pole),.0,.546)
            expect=opt-change[0]
            change[0]+=.48*expect
            gained+=.48*jac[0]*expect
        direction=np.where((change>=cap-1.e-6)&(need>=gained),.0,direction)
        change=np.clip(change+(need-gained)*direction/(np.dot(jac,direction)+.0003),.0,cap)
    # Advance with the knee still tracking the approach, then release the
    # direction progressively into the new support. No frame-index edits.
    tail=np.clip(late-ti,.118,.218)
    pre=np.clip(ti-early,.19,.337)
    peak=ti+.006
    for ix,bone in enumerate((j,k)):
        on=peak-pre*(1.05+.12*ix)
        off=peak+tail*(1.34+.31*ix)
        time=smoother(t,on,peak)*(1.-smoother(t,peak,off))
        if choice==3:time=smooth(time,h*.021)
        if choice>=4:
            # Treat the support transfer as a whole. The peak opening occurs
            # after passing the other shin, not as the toe first appears.
            initial=ti-np.clip(.779*pre,.163,.235)
            delay=np.clip(.27*tail,.028,.058)
            final=ti+np.clip(1.74*tail,.23,.356)+.025*ix
            if choice>=6:
                final=ti+np.clip(1.58*tail,.215,.326)+.033*ix
                delay=np.clip(.195*tail,.023,.048)
            if choice==5:final+=.045
            off0=t if choice==4 or choice>=6 else t-.014
            time=smoother(t,initial,ti+delay)*(1.-smoother(off0,ti+delay,final))
            delta0=float(np.interp(ti,t,time))
            time=smooth(time,.013*h)/np.clip(delta0,.90,1.)
        extra=change[ix]*time
        d=axes[ix][0]
        W=expv(d*extra[:,None])
        for b in (bone,bone+1):r[b]=W@r[b]
        if not ix:
            follow=1.-smoother(t,ti+.01,late-.007)
            if choice>=6:
                # Rotate the foot only while its sole is clearly off the floor.
                follow=smoother(t,early,ti-.02)*(1.-smoother(t,ti+.024,late-.013))
            foot=ry(s*.557*extra*follow)
            for b in (bone+2,bone+3):r[b]=foot@r[b]
    y=fixq(from_world(x[:,:3].copy(),r))
    # Emit only local leg rotations. Non-leg rotations remain exactly equal.
    out=x.copy()
    for b in (69,70,71,72,83,84,85,86):
        off=3+4*index[b]
        out[:,off:off+4]=y[:,off:off+4]
    a.passing=dict(at=ti,base=widen,goal=target,inputs=inputs,change=change,learned=predicted)
    return out
def arrival(q,debug=False,choice=2,net=None):
    x,a=shelter(q,True)
    out=passage(x,a,choice,net)if choice else None
    if out is None:out=x
    return (out,a)if debug else out
