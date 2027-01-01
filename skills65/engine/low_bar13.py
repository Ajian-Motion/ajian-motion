"""Obstacle in a continuous fast walk. Select adjacent supports on opposite
sides of a beam, then lift each independent swing without retiming the clip.
"""
from kin12 import *
from dataclasses import dataclass,replace
from course12 import Course,CourseTime,ramp,step_clock
from phase12 import Timeline
from course_pose12 import finish,coordinate
from cross12 import Crossing,barrier_stage
from action12 import envelope
from swing_recover13 import rephase,key_motion,intervals
from types import SimpleNamespace as NS
from scipy.interpolate import CubicSpline
@dataclass
class StepOver(Crossing):
    kind:str='bar'
    width:float=.112
    high:float=.145
    speed:float=1.852
    exit_speed:float=1.62
    clearance:float=.038
    timing:float=.0
    point:float=.494
    def check(self):
        if self.kind!='bar'or self.drop!=0.:raise ValueError('Fast walk over a bar on level ground')
        if not .025<=self.width<=.311 or not .026<=self.high<=.316:raise ValueError('Beam outside low-obstacle range')
        if not 1.033<=self.speed<=2.681 or (self.exit_speed and not .99<=self.exit_speed<=2.692):raise ValueError('Use steady walk or jog into this task')
        if min(self.after,self.before)<1.328 or max(self.after,self.before)>24:raise ValueError('Allow time for at least two steps')
        if self.run_up!=0.:raise ValueError('Use before for the approach time')
        if not .008<=self.clearance<=.092 or not .24<=self.point<=.756:raise ValueError('Invalid clearance or margin')
        if not .0<=self.timing<=1. or abs(self.angle)>38. or abs(self.approach)>55 or abs(self.departure)>55:raise ValueError('Crossing angle or timing outside range')
        if max(abs(self.angle+self.approach),abs(self.angle+self.departure))>65.:raise ValueError('Route runs along the beam')
        if not 30<=self.hz<=120 or not .7<=self.arm<=1.25:raise ValueError('Invalid timing or swing')
        return self
class PaceOver(CourseTime):
    def __init__(self,p,q,center):
        self.request=q
        self.center=center
        if len(p.levels)==1:
            self.ramps=[];self.stops=[]
            Timeline.__init__(self,replace(p,seconds=float(p.levels[0][1])))
        else:super().__init__(p)
    def phase_profile(self):
        step_clock(self)
        t=self.t;u=self.tau
        q=self.request
        if q.timing:
            key=t-self.center
            longer=float(getattr(q,'longer',0.))
            warp=-(.19*q.timing+.228*longer)*key*np.exp(-.5*(key/(.399+.066*longer))**2)
            u=np.interp(t+warp,t,u)
        # The chosen foot is the one which goes across first.
        # The right foot receives load centered around phase 0.18.
        # Move the opposite leg past that stationary foot first.
        target=.428+(.0 if q.left else .5)
        u+=2*target-float(np.interp(self.center,t,u))
        self.tau=u
        self.cad=self.c0=np.gradient(u,t)*60.
        self.phi=u*.5
        self.decode();coordinate(self)
def base_walk(q):
    initial=q.speed
    final=q.exit_speed or q.speed
    high=ease(q.high,.058,.246)
    mid=q.before
    command=Course(speed=initial,arm=q.arm,life=q.life,seed=q.seed,hz=q.hz,sharp=.463,brake=.923,
        pickup=.978,phase=0.,stride_width=1.+.115*high)
    length=q.before+q.after
    if abs(final-initial)<=.026:
        levels=((initial,length),)
    else:
        change=ramp(command,initial,final,.0)
        center=mid+(.211 if initial<final else -.142)
        levels=((initial,center-change.dt),(final,length-center-change.dt))
    command=replace(command,levels=levels)
    if q.angle or q.approach or q.departure:
        pivot=initial*q.before/(initial*q.before+final*q.after)
        angles=((.0,q.angle+q.approach),(.166*pivot,q.angle+q.approach),(.722*pivot,q.angle),
           (pivot+.275*(1.-pivot),q.angle),(pivot+.877*(1.-pivot),q.angle+q.departure),(1.,q.angle+q.departure))
        command=replace(command,turns=angles)
    ctrl=PaceOver(command,q,mid)
    x=finish(ctrl)
    return x,ctrl
def supports(p,r,t,j):
    h=1./np.median(np.diff(t))
    m=ground(p,r,j)
    low=m[:,:,1].min(1)
    velocity=length(np.gradient(m,t,axis=0))
    speed=(velocity+24.*np.maximum(.0,m[:,:,1]-low[:,None]-.025)).min(1)
    valid=(speed<.762)&(low<.025)
    out=[]
    for i,j1 in intervals(valid):
        if j1-i<max(2,.061*h):continue
        best=i+int(np.argmin(speed[i:j1]))
        out.append(NS(a=i,b=j1-1,t=float(np.mean([t[i],t[j1-1]])),load=best,j=j,mask=valid))
    return out
def split(x,q,t):
    p,r=fk(x)
    first=71 if q.left else 85
    other=156-first
    leg=supports(p,r,t,first)
    anchor=supports(p,r,t,other)
    combos=[]
    for i,a in enumerate(anchor[:-1]):
        for m,v in enumerate(leg[1:]):
            if a.t<v.t<anchor[i+1].t and leg[m].t<a.t:
                w=(v.t+a.t)*.5
                combos.append((abs(w-q.before),i,m))
    if not combos:raise ArithmeticError('No pair of reliable landing supports')
    e,i,m=min(combos)
    prev=anchor[i];front=leg[m+1]
    a0=sole_area(p,r,other)[prev.load,:,2].max()
    b0=sole_area(p,r,first)[front.load,:,2].min()
    space=b0-a0-q.width
    if space<=.048:raise ValueError('Not enough room between feet for this crossing')
    margin=float(getattr(q,'margin',0.))
    if margin>0:
        # Treat point as the preferred center, then leave room for the
        # heel to settle after the foot has fully cleared the rear face.
        high=q.high+q.clearance
        tail_room=min(.128,.046+.233*high)*margin
        last=min(.197,.077+.347*high)*margin
        scale=min(1.,space/(tail_room+last))
        edge=a0+np.clip(q.point*space,tail_room*scale,space-last*scale)
    else:edge=a0+q.point*space
    swings=[(first,leg[m].b,front.a),(other,prev.b,anchor[i+1].a)]
    return edge,swings,NS(before=prev,after=front,fromEdge=float(edge-a0),toEdge=float(b0-edge-q.width))
def gap_height(points,q):
    z=points[...,2]
    dist=np.maximum(.0,np.maximum(-z,z-q.width))
    return np.maximum(.0,q.high+q.clearance-dist*2.06)-points[...,1]
def cross_marks(a,points,j,i,k):
    t=a.t;q=a.q
    mid=(q.width*.5)
    stamp=float(np.interp(mid,np.maximum.accumulate(points[i:k+1,:,2].mean(1)),t[i:k+1]))
    return NS(j=j,start=i,end=k,t0=t[i],t1=t[k],at=stamp)
def clear_swing(x,a):
    p,r=fk(x);q=a.q;t=a.t
    out=x;a.foot=[]
    fine=np.linspace(-.5,.5,max(3,round(197/q.hz)+1))/q.hz
    for j,i,k in a.steps:
        marker=sole_area(p,r,j)
        v=cross_marks(a,marker,j,i,k)
        segment=np.arange(i,k+1)
        u=t[segment,None]+fine[None,:]
        over=CubicSpline(t,marker)(u)
        needed=gap_height(over,q).max((1,2))
        goal=np.zeros(len(x));goal[segment]=np.maximum(.0,needed)
        guide=envelope(goal,q.hz*.089,.0012)
        blend=smoother(t,t[i],t[i]+.078)*(1.-smoother(t,t[k]-.078,t[k]))
        extra=blend*guide
        raw=p[j].copy()
        raw[:,1]+=extra
        rephase(p,r,j,raw)
        out=key_motion(out,r,j,extra>1.e-7)
        v.height=extra
        a.foot.append(v)
    return out
def finish_step(x,a):
    q=a.q;t=a.t
    a.root=x[:,:3];a.x=x
    a.scene=barrier_stage(q,float(x[0,2]-1.452),float(x[-1,2]+1.596),max(3.04,2.*abs(x[:,0]).max()+.98))
    a.events=[['前脚离地',float(a.foot[0].t0)],['前脚过木条',a.foot[0].at],
           ['转到前脚支撑',float(a.foot[0].t1)],['后脚过木条',a.foot[1].at],
           ['后脚落地',float(a.foot[1].t1)]]
    if not np.isfinite(x).all():raise ArithmeticError('Non-finite result')
    return x
def body_plan(q):
    x,c=base_walk(q)
    t=np.arange(len(x))/q.hz
    edge,steps,b=split(x,q,t)
    x[:,2]-=edge
    a=NS(t=t,q=q,steps=steps,ground=b,base=x,mover=c,offset=edge)
    return x,a
def step_across(cfg,debug=False):
    q=StepOver(**cfg)if isinstance(cfg,dict)else cfg
    x,a=body_plan(q.check())
    x=finish_step(clear_swing(x,a),a)
    return (x,a)if debug else x
