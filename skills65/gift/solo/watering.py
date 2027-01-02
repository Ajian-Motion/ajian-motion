"""Direct a handheld pot along a row of targets in metres. No authored
poses are required. Realise the stance, learned pouring response and
one-hand grip continuously on the same time axis. Local the public skeleton coordinates.
"""
from __future__ import annotations
from dataclasses import dataclass
from types import SimpleNamespace as State
import numpy as np
from am import (HZ, RAD, EY,EZ,EX,L,LEG,ID,ids,par,xyz,ry,align,blend,mv,tr,unit,dot,length,cross,flat,
                angle,clock,V,from_world,Rigid,feet12,fixq,smoother,smooth,align,grip12,fk)
from control import Actor,shift_time
from scipy.interpolate import CubicSpline
from water_field import predict
@dataclass(frozen=True)
class Watering:
    # Stations are the lateral positions of each plant. Positive x is right.
    stations: tuple=(-.29,.29)
    hand: int=1
    seconds: float | tuple=1.36
    reach: float | tuple=.701
    height: float | tuple=.477
    aim: float | tuple=0.
    tip: float=31.
    cadence: float=1.
    model: str='group'
    seed: int=37
    lift: float=.0
    travel: float=1.
    life: float=.79
    step: str='open'
    def fields(self):
        if self.step not in ('open','stagger','loaded'):raise ValueError('stance')
        x=np.array(self.stations,float)
        if x.ndim!=1 or not 1<=len(x)<=7 or np.max(abs(x))>8.:raise ValueError('provide one to seven lateral target positions in metres')
        if self.hand not in (-1,1)or not 25.<=self.tip<=40. or not .66<=self.cadence<=1.33 or not -.048<=self.lift<=.086:raise ValueError('bad pouring controls')
        if not .0<=self.life<=1.16 or not isinstance(self.seed,(int,np.integer))or not 0<=int(self.seed)<2**62:raise ValueError('gesture gain or seed')
        if not .5<=self.travel<=1.57:raise ValueError('unexpected spacing of contacts in time')
        def field(v,low,high,name):
            a=np.broadcast_to(np.asarray(v,float),x.shape).copy()
            if not np.isfinite(a).all()or (a<low).any()or (a>high).any():raise ValueError('invalid '+name)
            return a
        dif=np.abs(np.diff(x))
        if not np.isfinite(x).all()or np.any((dif<.394)|(dif>1.28)):raise ValueError('lateral distance between plants must be .394 to 1.28 m')
        return State(X=x,Z=field(self.reach,.577,.813,'reach'),soil=field(self.height,.28,.589,'soil height'),
               dwell=field(self.seconds,.62,5.5,'seconds'),aim=field(self.aim,-.09,.09,'lateral offset'))
ARM=length(L[8])+length(L[9])
# The rear handle leans slightly back relative to the body of the pot.
GRIP=mv(xyz(-.169,.0,.0),EY)
END=np.array([0.,.002,.369])
def schedule(c):
    f=c.fields();s=c.hand
    # The distances between work stances beat with the sequence of targets.
    f.work=f.X-s*.208+f.aim
    at=[];moves=[];leave=.0;rng=np.random.default_rng(c.seed)
    for i,(x,d)in enumerate(zip(f.work,f.dwell)):
        start=leave+(1.207 if i==0 else .901)/c.cadence
        end=start+d
        at.append(State(i=i,start=start,end=end,dwell=d,spin=rng.uniform(-1.,1.),phase=rng.uniform(-.86,1.4)))
        if i+1<len(f.work):
            dist=f.work[i+1]-x
            if abs(dist)<.161:raise ValueError('adjust the stance offsets')
            count=int(np.ceil(abs(dist)/.405))
            step=dist/count
            span=(.837+.926*abs(step))*c.travel/c.cadence/(1.+.252*(count>1))
            span=max(span,.968*abs(step)+.489)
            if c.step in ('stagger','loaded'):
                scale=np.clip(c.travel/c.cadence,.77,1.552)
                span=((.389+.421*abs(step))*(2.+.795/count))*scale
            left=end+.543/c.cadence
            for j in range(count):
                moves.append(State(i=i,start=left+j*span,end=left+(j+1)*span,span=span,dist=step,fromX=x+j*step,order=j,steps=count))
            leave=left+count*span
    t=clock(end+1.443/c.cadence)
    return State(c=c,f=f,t=t,n=len(t),s=s,at=at,moves=moves)
def motion(c=Watering()):
    from water_step import footwork,pose
    from water_aim import design,handle
    u=schedule(c)
    footwork(u)
    design(u)
    pose(u)
    handle(u)
    u.body=u.a.finish()
    return u
