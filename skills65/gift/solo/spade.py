"""Two-handed earth/snow work. Separate the predicted full-body response,
a solid handle and two support contacts. +Z is the scoop direction. The
rear hand is the dominant hand. Angles in degrees, distances in metres.
"""
from types import SimpleNamespace as Record
from dataclasses import dataclass,replace
import numpy as np
import spade_field as field
from am import RAD,HZ,EY,EX,EZ,ID,L,T,ids,LEG,unit,xyz,ry,tr,align,mv,length,dot,cross,V,blend,wrap,smooth,smoother,clock,from_world,fk
from control import Actor,Rigid
from pressure_posture import capped
from action12 import mirror,orient_world
@dataclass(frozen=True)
class Scoop:
    cycles:int=2
    period:float=4.23
    discharge:float=54.
    height:float=.791
    advance:float=.0
    rear:int=1
    handle:float=1.11
    spacing:float=.413
    grip:str='straight'
    width:float=.0
    depth:float=.022
    heading:float=.0
    seed:int=115
    variation:float=.43
    response:float=1.
    model:str='release'
    contact:str='coordinated'
    transition:str='regular'
    def check(self):
        if self.transition not in ('regular','unload'):raise ValueError('support transition')
        if not isinstance(self.cycles,int) or not 1<=self.cycles<=10:raise ValueError('1 to 10 strokes')
        if not 2.81<=self.period<=(6.49 if self.cycles==1 else 5.41):raise ValueError('duration outside supported range')
        if self.rear not in (1,-1):raise ValueError('rear hand')
        if self.grip not in ('straight','cross'):raise ValueError('rear handle style')
        if not .0<=self.advance<=.763:raise ValueError('distance between strokes')
        if not .937<=self.handle<=1.312 or not .312<=self.spacing<=.536:raise ValueError('tool geometry')
        if not .0<=self.depth<=.055 or not .0<=self.variation<=1. or not .0<=self.response<=1.:raise ValueError('control weight')
        if not (-77.<=self.discharge<=77.):raise ValueError('turn range')
        if not .395<=self.height<=.947:raise ValueError('lift range')
        if self.width and not .147<=self.width<=.384:raise ValueError('stance width')
        if not np.isfinite(self.heading):raise ValueError('invalid yaw')
        if self.contact not in ('first','coordinated'):raise ValueError('contact revision')
        if self.model not in ('steady','direction','full','neural','release'):raise ValueError('basis')
        return self
def wave(u,at,fwhm):
    return np.exp(-.5*((u-at)/fwhm)**2)
def timegrid(c):
    # Start after the previous release. The low part and the lift are
    # within one phase; the stream never returns to a resting pose inside.
    c.check()
    n=c.cycles;rng=np.random.default_rng(c.seed)
    base=c.period
    times=base*(1.+c.variation*np.clip(rng.normal(0.,.071,n),-.122,.12)) if n>1 else np.full(1,base)
    a=np.cumsum(np.r_[0.,times])
    t=clock(float(a[-1]))
    part=np.searchsorted(a,t,side='right').clip(1,n)-1
    progress=(t-a[part])/times[part]+part
    # Smooth duration changes in the interior, ease into the first action.
    P=smooth(progress,.121*HZ)
    s=np.minimum(1.,t/.37);f=np.minimum(1.,(t[-1]-t)/.42)
    P=np.where(t<.37,progress*s*(2.-s),P)
    P=np.where(t>t[-1]-.42,n-(n-progress)*f*(2.-f),P)
    P=np.clip(P,.0,n);u=P-.312
    i=np.floor(u+1.e-10).astype(int)
    local=u-i
    knots=np.arange(n)+.24
    e=c.variation*(rng.normal(size=(n,3))@np.diag([3.21,.057,.0]))
    e-=e.mean(0)
    z=np.column_stack([np.interp(u,knots,r)for r in e.T])
    args=np.column_stack([c.discharge+z[:,0],c.height+z[:,1],np.full(len(t),c.advance),np.interp(u,knots,times)])
    # The sparse stationary recordings show one preferred release side.
    # For a reverse throw, use the upper-body relationship from travelling work.
    mix=smoother(-args[:,0],10.,51.)
    supplied=args.copy()
    supplied[:,2]+=mix*np.maximum(.0,.675-supplied[:,2])
    timing=field.load('timing')['coef']
    traits=np.column_stack([np.ones(len(t)),args[:,0]/60.,(args[:,1]-.65)/.245,args[:,2]/.78,(args[:,3]-3.95)/1.26])
    schedule=traits@timing
    peak=schedule[:,0].clip(.321,.546)
    phase=field.warp(local,peak)
    q=Record(c=c,n=len(t),t=t,u=u,i=i,local=local,phase=phase,inputs=args,supplied=supplied,timing=schedule,peak=peak)
    q.lows=[int(np.argmin(abs(u-j)))for j in range(n)]
    q.highs=[int(np.argmin(abs(u-peak-j)))for j in range(n)]
    return q
def infer(u):
    c=u.c;y=field.predict(u.supplied,u.phase,c.model)
    if c.response<1.:
        baseline=field.predict(u.supplied,u.phase,'steady')
        y=baseline+c.response*(y-baseline)
    u.y=y
    def col(k):return y[:,field.D[k]]if k in field.D else y[:,field.C[k]]
    u.get=col
    u.axis=unit(col('spine'))
    u.hip=unit(col('hip'));u.clav=unit(col('clav'))
    u.hip_yaw=np.unwrap(np.arctan2(-u.hip[:,2],u.hip[:,0]))
    u.yaw=np.unwrap(np.arctan2(-u.clav[:,2],u.clav[:,0]))
    return u
def move(u):
    from spade_support import locate
    from spade_posture import shape
    from spade_implement import align_tool,grasp
    if u.fit.get('recover',.0):
        from spade_balance import energize
        energize(u)
    locate(u)
    a=shape(u)
    align_tool(a,u)
    grasp(a,u)
    return a
def scoop(c=None,**kwargs):
    if c is not None and kwargs:raise ValueError('provide either a Scoop or its fields')
    c=c if c is not None else Scoop(**kwargs)
    return produce(c)
def produce(c,fit=None):
    u=infer(timegrid(c))
    u.fit=fit if fit is not None else ({k:float(v) for k,v in field.load('grip').items()} if c.contact=='coordinated'else {})
    if c.transition=='unload' and fit is None:
        u.fit.update({k:float(v) for k,v in field.load('transfer').items()})
        u.fit['landing']=1.
    actor=move(u)
    body=actor.finish()
    tool=u.tool
    if c.rear<0:
        body=mirror(body)
        x=np.diag([-1.,1.,1.])
        tool=Rigid(tool.center@x,x@tool.rotation@x)
    if abs(c.heading)>1.e-8:
        B=ry(c.heading*RAD)
        body=orient_world(body,c.heading)
        tool=Rigid(mv(B,tool.center),B@tool.rotation)
    return Record(c=c,body=body,control=u,actor=actor,tool=tool)
