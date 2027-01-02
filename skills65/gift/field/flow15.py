"""Continuous water controls. One net, one evolving phase and one solver.
No loading of isolated swim clips or style weights in this module.
"""
from __future__ import annotations
from pathlib import Path
from types import SimpleNamespace as State
from dataclasses import dataclass
import numpy as np
from scipy.ndimage import gaussian_filter1d as gf
from scipy.interpolate import PchipInterpolator,CubicSpline
import current as net
from swimmer import SEA,Swim,animate,ry,mv,EY,EZ,HZ,integrate,RAD,smooth
@dataclass(frozen=True)
class Trip:
    """Duration and timing are independent of the demonstration timeline."""
    tempo:float=1.
    approach:int=2
    underwater:int=2
    depart:int=1
    plunge:float=.77
    yaw:float=0.
    phase:float=.196
    strength:float=.61
    speed:float=1.27
    water:float=SEA
    start:float=0.
    mirror:bool=False
def controls(req,plan=True):
    if not .65<=req.tempo<=1.45:raise ValueError('tempo 0.65 to 1.45')
    if not .43<=req.plunge<=1.04:raise ValueError('check depth')
    if any(n<1 or n>20 or int(n)!=n for n in (req.approach,req.underwater,req.depart)):raise ValueError('stroke counts 1–20')
    if not 0.<=req.strength<=1. or not .40<=req.speed<=2.12:raise ValueError('check drive')
    strength=req.strength
    # Build a monotone stroke clock. Events only change control values.
    # The swimmer starts with a scull, then has time for a catch, extension
    # and press; moving the cue never resets the arm or root transform.
    durations=[1.49,1.72,(req.approach+.125)/(.67+.23*strength),1.91,
               (req.underwater+.07)/(.57+.174*strength),1.82,
               (req.depart+.08)/(.67+.23*strength),1.78,1.77]
    advances=[1.16,1.32,req.approach+.19,1.55,req.underwater+.075,1.36,req.depart+.077,1.23,1.32]
    anchors=np.r_[0.,np.cumsum(durations)]/req.tempo
    a,b,c,d,e,f,g,h=anchors[1:-1]
    t=np.arange(round(anchors[-1]*HZ)+1)/HZ
    cycles=np.r_[0.,np.cumsum(advances)]-1.53+req.phase
    phase=PchipInterpolator(anchors,cycles)(t)
    phase=gf(phase,1.6,mode='reflect')
    phase[:7]=phase[7]-(7.-np.arange(7))*(phase[8]-phase[7])
    phase[-7:]=phase[-8]+(np.arange(7)+1.)*(phase[-8]-phase[-9])
    if plan:
        from clock15 import schedule
        phase=schedule(t,anchors,phase,req.phase-Trip.phase)
    def time_event(t0,t1,label):
        return net.transition((t-t0)/(t1-t0),label)
    m0,_,on,_=time_event(a,b,'start')
    m1,_,off,_=time_event(g,h,'stop')
    _,d0,_,down=time_event(c,d,'dive')
    _,d1,_,up=time_event(e,f,'rise')
    moving=m0*m1;sub=d0*d1
    n=(net.ramp((t-a)/(b-a))*net.ramp((h-t)/(h-g)))
    level=sub*(1.-np.minimum(1.,np.abs(down+up)))
    reach=.33+.35*moving+.17*sub+.083*level
    look=-.058+.156*moving+.66*sub+.012*level
    rate=(.718+.073*strength)+.174*level
    sign=-1. if req.mirror else 1.
    yaw_cmd=req.yaw*sign
    turn_profile=net.smooth5((t-b)/(g-b))
    theta=(req.start+yaw_cmd*turn_profile)*RAD
    turning=np.gradient(yaw_cmd*turn_profile)*HZ
    spin=theta if not req.mirror else req.start*2*RAD-theta
    force=strength*np.abs(on+off+down+up)
    x=net.features(phase,rate,moving,sub,turn=turning,head=look,reach=reach,
              start=on+off,dive=down+up,stress=force)
    speed=req.speed*(net.smooth5((t-a+.17)/(b-a+.11))*net.smooth5((h-.28-t)/(h-g-.33)))
    depth=.40-.192*moving+(req.plunge-.208)*net.smooth5((t-c)/(d-c))*net.smooth5((f-t)/(f-e))
    Q=ry(spin)
    path=integrate(mv(Q,EZ)*speed[:,None]);path[:,1]=req.water-depth
    return State(t=t,phase=phase,x=x,moving=moving,depth=sub,turn=turning,rate=rate,speed=speed,
                 path=path,Q=Q,knots=anchors)
def render_fields(control,field,req,balance=1.):
    q=net.mirror(field) if req.mirror else field.copy()
    # Filter directions before the contact projection. Do not bake a pause
    # at segment boundaries. Preserve the velocity of fast cyclic actions.
    q=smooth(q,1.81/max(.75,req.tempo))
    # At emergence the foot can finish recovering while the thigh already
    # changes direction. Stabilise the ankle *relative to its own shin*.
    from swimmer import align,rotvec,expv
    for k in (11,17):
        sh=net.unit(q[:,k]);toe=net.unit(q[:,k+1])
        local=rotvec(align(sh,toe))
        q[:,k+1]=mv(expv(smooth(local,2.18)),sh)
    q[:,1:]=net.unit(q[:,1:])
    # At a depth change a circular arm recovery and the motion of the
    # entire trunk need not reverse together. Share its angular impulse
    # across the limbs. Keep smaller periodic changes outside the transition.
    from swimmer import unit,cross
    accel=gf(np.abs(np.gradient(control.depth))*HZ,4.)
    active=net.ramp((accel-.027)/.38)
    path_dir=unit(np.gradient(control.path,axis=0))
    z=np.einsum('nji,nj->ni',control.Q,path_dir)
    # Begin the pitch impulse before depth velocity peaks, carry a fraction
    # of it beyond the cue, and share it across the whole body. A narrow
    # binary depth mask used to kick the chest down as the legs extended.
    tau=8.6/max(.78,req.tempo)
    z0=smooth(z,tau)
    weight=smooth(active,tau)[:,None]
    goal=unit((1.-.22*weight)*unit(smooth(q[:,1],tau))+.22*weight*z0)
    advance=unit(q[:,1]*(1.-balance*weight)+balance*weight*goal)
    guide=advance
    u=rotvec(align(q[:,1],guide))
    u*=np.minimum(1.,.279/np.maximum(np.linalg.norm(u,axis=1,keepdims=True),1.e-7))
    rot=expv(u)
    q[:,1:]=np.einsum('nij,nkj->nki',rot,q[:,1:])
    q[:,0]=np.tanh(q[:,0]/.078)*.078
    q[:,0]+=(smooth(q[:,0],6.3)-q[:,0])*active[:,None]
    x=animate(q,control.path,control.Q)
    return Swim(x,control.t,control.phase,control.path,control.Q,q,req.water)
def generate(req=Trip(),weights=None):
    control=controls(req)
    return render_fields(control,net.predict(control.x,weights),req)

@dataclass(frozen=True)
class Stroke:
    """Physical intent controls for the same network used by Trip.
    The provided mounting presets set controls only: no model selection."""
    tempo:float=.76
    intensity:float=.59
    speed:float=1.28
    moving:float=1.
    submerged:float=0.
    alternating:float=0.
    single:float=0.
    reach:float=.70
    face_down:float=.09
    kicks:int=1
    breathe_every:int=3
    heading:float=0.
    rate_of_turn:float=0.
    water:float=SEA
    phase:float=.0
    mirror:bool=False

def recipe(kind):
    if kind=='crawl':return Stroke(.655,.53,1.60,alternating=1.,reach=.926,face_down=.69,kicks=3)
    if kind=='breast':return Stroke(.79,.53,1.25,reach=.745)
    if kind=='tread':return Stroke(.752,.33,0.,moving=0.,reach=.33,face_down=-.061)
    if kind=='submerge':return Stroke(.92,.52,1.32,submerged=1.,reach=.93,face_down=.77)
    if kind=='side':return Stroke(.84,.51,1.24,single=1.,reach=.36,face_down=.27)
    raise ValueError('expected crawl, breast, tread, submerge or side')
def swim(req:Stroke,seconds=5.,weights=None):
    if seconds<.5 or seconds>120.:raise ValueError('duration 0.5 to 120s')
    if req.kicks<1 or req.kicks>3:raise ValueError('use 1 to 3 leg cycles')
    t=np.arange(round(seconds*HZ)+1)/HZ
    phase=t*req.tempo+req.phase
    sign=-1. if req.mirror else 1.
    pivot=req.rate_of_turn*sign+0.*t
    face=net.turn_mask(phase,req.breathe_every)*req.alternating
    v=net.features(phase,req.tempo,req.moving,req.submerged,req.alternating,req.single,
                   req.kicks,pivot,req.face_down,req.reach,face=face)
    field=net.predict(v,weights)
    if req.mirror:field=net.mirror(field)
    base=field[:,0]
    field=net.unit(smooth(field,1.46)[:,1:])
    y=np.concatenate([smooth(base,1.72)[:,None],field],axis=1)
    Q=ry((req.heading+req.rate_of_turn*t)*RAD)
    path=integrate(mv(Q,EZ)*req.speed)
    path[:,1]=req.water-(.394-.191*req.moving-.103*req.alternating+.547*req.submerged+.10*req.single)
    x=animate(y,path,Q)
    return Swim(x,t,phase,path,Q,y,req.water)
