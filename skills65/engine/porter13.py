"""I8 | Messages are in world metres, speed in m/s and time in seconds.
The walking trajectory is prepared once, independently of object locations.
Each leg has a persistent support clock even when a later intent changes.
"""
from dataclasses import dataclass,asdict,replace
from types import SimpleNamespace as NS
from copy import copy
from kin12 import *
from pass_by12 import (PassBy,Find,base_walk,project,schedule_goal,anchor_torso,
                       raising,low_step,opposite,keep_bottle,aim_pass)
from grip12 import wrist,estimate
from body12 import solve
from objects12 import object_offset
from ways13 import perform
from corner13 import Corner

@dataclass
class Mark:
    alongside:float=1.637
    side:float=.497
    height:float=.911
    x:float=None
    z:float=None
    def check(self):
        if not (self.x is None)==(self.z is None):raise ValueError('supply x and z together')
        if not .0<=self.height<=1.316:raise ValueError('unsupported surface')
        pos=[self.alongside,self.side,self.height]+([]if self.x is None else [self.x,self.z])
        if not all(np.isfinite(pos)):raise ValueError('invalid object coordinates')
        return self
def mark(r):
    if r is None:return None
    return (r if isinstance(r,Mark)else Mark(**r)if isinstance(r,dict)else Mark(*r)).check()

@dataclass
class Parcel:
    start:object=(1.637,.497,.911)
    finish:object=None
    kind:str='cup'
    radius:float=.034
    size:float=.0
    notice:float=-1.
    cancel:float=-1.
    name:str=''
    def check(self):
        if self.kind not in ('cup','bottle','orange','ball'):raise ValueError('choose cup, bottle, orange or ball')
        if not .026<=self.radius<=.046 or not(self.size==0. or .063<=self.size<=.236):
            raise ValueError('outside the calibrated hand sizes')
        if self.start is None:raise ValueError('a parcel needs a pickup point')
        if self.notice>=0. and .0<=self.cancel<self.notice:raise ValueError('cancel precedes decision')
        return self
    @property
    def vessel(self):return self.kind in ('cup','bottle')
    @property
    def size_m(self):return (self.size or (.175 if self.kind=='bottle'else .107))if self.vessel else self.radius*2.
    @property
    def above(self):return object_offset(self.kind,self.radius,self.size_m)

@dataclass
class Errand:
    seconds:float=5.793
    speed:float=1.34
    hz:int=60
    phase:float=.163
    seed:int=81132
    life:float=.89
    gait:str='auto'
    occupied:str='none'
    angle:float=.0
    turn_at:float=2.91
    duration:float=1.287
    apex:float=0.
    exit:float=0.
    angles:tuple=()
    speeds:tuple=()
    parcels:tuple=()
    skill:float=1.
    support:float=1.
    attention:float=1.
    def check(self):
        if type(self.seed)is not int or self.seed<0 or type(self.hz)is not int or not 30<=self.hz<=100:
            raise ValueError('invalid seed or frequency')
        if not 2.02<=self.seconds<=28. or not .71<=self.speed<=5.36:raise ValueError('outside supported pace or duration')
        if self.occupied not in ('left','right','none') or not .0<=self.support<=1. or not .0<=self.attention<=1.:
            raise ValueError('invalid hand or modulation')
        if len(self.parcels)>10:raise ValueError('up to ten items in a single pass')
        if self.angle and (self.angles or self.speeds):raise ValueError('use a corner or an explicit path')
        if self.gait not in ('walk','run','sprint','auto','mix'):raise ValueError('unknown gait')
        return self
def parcels(task):
    return [(p if isinstance(p,Parcel)else Parcel(**p)).check()for p in task.parcels]
def prepare(task,way_model=None):
    p=task.check();h=p.hz
    if p.angle:
        q=Corner(enter=p.speed,exit=p.exit or p.speed,apex=p.apex or p.speed,
            before=p.turn_at-.5*p.duration,width=p.duration,after=p.seconds-p.turn_at-.5*p.duration,
            clock=p.phase,hz=h,turn=p.angle,seed=p.seed,life=p.life)
        x,b,cues=perform('Corner',asdict(q),way_model)
    else:
        carrier=PassBy(seconds=p.seconds,speed=p.speed,hz=h,seed=p.seed,life=p.life,
              phase=p.phase,gait=p.gait,angles=p.angles,speeds=p.speeds,targets=(),occupied=p.occupied,skill=p.skill)
        x,b=solve(base_walk(carrier.closed()),True)
        cues=[['开始转向',p.angles[1][0]]]if len(p.angles)>2 else []
    t=np.arange(len(x))/h
    body,r=fk(x)
    w=b.window
    v=b.v[w]
    heading=b.heading[w]
    assert len(v)==len(x)==len(heading)
    path=b.path[w].copy()
    path[:,1]=.0
    return NS(p=p,hz=h,t=t,base=x,zero=t*.0,pre=r,body=body,root=x[:,:3],path=path,heading=heading,
        axes=ry(heading),v=v,cues=cues)
def freeze(task,origin,start):
    index=int(np.clip(round(start.alongside*origin.hz),0,len(origin.path)-1))
    location=origin.path[index]+origin.axes[index,:,0]*start.side
    if start.x is not None:location=np.array([start.x,.0,start.z])
    location[1]=start.height+task.above
    if start.x is None and not .12<=start.alongside<=origin.t[-1]-.031:
        raise ValueError('the object lies outside the active timeline')
    return location
def site(a,v,land,release=False):
    point=freeze(v,a,land)
    # Reuse I2's moving-source timing model. A drinking vessel has a
    # different vertical centre from a sphere on the same table.
    opt=Find(alongside=land.alongside,x=point[0],z=point[2],height=float(point[1]-v.radius),radius=v.radius,
           notice=v.notice if not release else -1.,cancel=v.cancel if not release else -1.)
    g=project(a,opt)
    g.site=land
    g.place=release
    g.fruit=not v.vessel
    if v.vessel:
        diff=point-a.path
        dist=length(flat(diff))
        fwd=dot(diff,a.axes[:,:,2])
        margin=.192+.046*g.run+.041*g.low+.012*release
        # Early interception is important when speed increases. A nearby
        # step can be chosen within a short band but the gait stays put.
        offset=dot(diff,a.axes[:,:,0])*g.s
        shoulder=estimate(a.root,a.pre,wrist(g.s)-2)
        reach=length(point-shoulder)
        error=np.square((fwd-margin)/.139)+np.square((offset-g.width)/.29)
        error+=.55*np.square((a.t-a.t[g.near])/.313)+.56*np.square(np.maximum(reach-.543,0.)/.078)
        error+=np.maximum(abs(a.t-a.t[g.near])-.435,.0)*27.
        g.i=int(np.argmin(error));g.t=float(a.t[g.i]);g.dt=a.t-g.t;g.lead=float(fwd[g.i])
        g.attack+=.069+.063*release
        g.leave+=.035
        if g.h>.05 and g.h<.426 and g.speed>2.47:g.outer=True
    if g.t<.221 or g.t>a.t[-1]-.118:g.outer=True
    schedule_goal(a,g)
    return g
def requests(a,jobs,time_event=None):
    records=[];active=[];available={1:-1.,-1:-1.}
    plan=[]
    denied=getattr(a,'denied',{})
    for k,v in jobs.items():
        take=site(a,v,mark(v.start));put=site(a,v,mark(v.finish),True)if v.finish is not None else None
        for event in (take,put):
            if event is None:continue
            if time_event:time_event(a,event)
            if (k,event.place)in denied or (event.late and time_event):
                late=event.late
                event.outer=True
                schedule_goal(a,event)
                event.late=late
        plan.append((take.t,k,v,take,put))
    # World placements can be specified independently of the time hint.
    for stamp,k,v,take,put in sorted(plan,key=lambda e:(e[0],e[1])):
        s=take.s
        if take.t<available[s]:
            take.outer=True;take.busy=True
            schedule_goal(a,take)
        if put is not None:
            if put.t-take.t<.751:raise ValueError('the two locations are too close for this handover')
            if put.s!=s:raise ValueError('placement must stay on the same hand side')
            if take.outer or take.abort or take.late:put.outer=True
            if put.outer:schedule_goal(a,put)
            if take.outer:put.consider=a.zero.copy()
        active.append(take)
        if put is not None and not put.outer:active.append(put)
        if not (take.outer or take.late):
            if take.abort:available[s]=take.p.cancel+.146
            else:available[s]=put.t+.418 if put and not put.outer else a.t[-1]+.991
        records.append(NS(idx=k,item=v,incoming=take,outgoing=put,s=s,side='左手'if s<0 else'右手'))
    return records,active
def state(origin,pieces):
    a=copy(origin)
    a.pre=origin.pre.copy();a.r=origin.pre.copy();a.root=origin.base[:,:3].copy()
    a.objects=[];a.events=list(a.cues)
    a.trips,a.goals=requests(a,pieces)
    low_step(a);anchor_torso(a);raising(a);aim_pass(a);opposite(a)
    return a
