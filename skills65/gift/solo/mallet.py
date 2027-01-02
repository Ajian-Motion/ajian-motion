"""One-handed repeated impacts. A local skill, not a collection of strike clips.
Caller supplies surface, mark, stance, desired cadence and hammer dimensions.
The predictor supplies the motion within each stroke. A separate contact solve
keeps the tool rigid while the striking face meets a changing work surface.
Angles for the public interface in degrees; internal rotations in radians.
"""
import numpy as np
from types import SimpleNamespace as Record
from dataclasses import dataclass
from am import RAD,HZ,EX,EY,EZ,L,ID,LEG,dot,cross,angle,length,tr,mv,unit,ry,xyz,align,blend,wrap,V,smooth,smoother
from control import Actor,Rigid,phase
import mallet_field as field
@dataclass(frozen=True)
class Hammer:
    task:str='bench'
    hand:int=1
    hits:int=5
    period:float=.459
    amplitude:float=.244
    depth:float=.058
    shaft:float=.231
    face:float=.056
    first:float=1.483
    finish:float=1.435
    target:tuple=()
    schedule:tuple=()
    reach:tuple=()
    contact:float=1.
    activity:float=1.
    rhythm:float=.591
    seed:int=519
    model:str='skill'
    stance:str='trained'
    balance:float=.0
    def check(self):
        if self.stance not in ('prior','trained'):raise ValueError('stance profile')
        if self.task not in ('bench','ground','low_wall','high_wall'):raise ValueError('unknown work height')
        if self.hand not in [-1,1]:raise ValueError('hand sign')
        if self.hits<1 or self.hits>14 or not isinstance(self.hits,int):raise ValueError('strike count')
        if not .347<=self.period<=.685:raise ValueError('unsupported spacing')
        if not .122<=self.amplitude<=.352:raise ValueError('unsupported amplitude')
        if not .0<=self.depth<=.097:raise ValueError('drive depth')
        if not .161<=self.shaft<=.29 or not .039<=self.face<=.086:raise ValueError('tool dimensions')
        if self.target and (len(self.target)!=3 or not np.isfinite(self.target).all()):raise ValueError('target is an xyz point')
        if not .862<=self.first<=1.946 or not .711<=self.finish<=1.931:raise ValueError('entry or exit time')
        if self.schedule and (len(self.schedule)!=self.hits or np.any(np.diff(self.schedule)<.331) or np.any(np.diff(self.schedule)>.766) or not .848<=self.schedule[0]<=1.92):raise ValueError('times of strikes in seconds')
        if self.reach and (len(self.reach)!=self.hits or np.any(np.array(self.reach)<.095) or np.any(np.array(self.reach)>.397)):raise ValueError('per-hit clearance')
        if not all(.0<=v<=1. for v in (self.contact,self.activity,self.rhythm,self.balance)):raise ValueError('weights require [0,1]')
        return self
def clocks(c):
    c.check()
    n=c.hits;s=c.hand
    bench=c.task=='bench';kneel=c.task in ('ground','low_wall')
    flat=bench or c.task=='ground'
    kind='ground' if bench else c.task
    family=field.weights('contact')[kind].copy()
    if c.rhythm:
        m=field.weights('tempo')
        # The variability across adjacent intervals is better supported
        # than any assumed repeated slow/strong trend over many strikes.
        z=np.random.default_rng(c.seed).normal(size=(n,2))@m['map'].T
        z=(z-z.mean(0))*c.rhythm
        z+=np.linspace(-.5,.5,n)[:,None]*m['drift']*c.rhythm
    else:z=np.zeros((n,2))
    durations=np.clip(c.period+z[:,0],.342,.698)
    amplitude=np.clip(c.amplitude+z[:,1],.115,.377)
    if c.reach:amplitude=np.array(c.reach)
    if c.schedule:
        hits=np.asarray(c.schedule)
        if n>1:durations=np.r_[hits[1]-hits[0],np.diff(hits)]
    else:hits=c.first+np.r_[.0,np.cumsum(durations[1:])]
    # Contacts belong to the output clock. Preserve their actual tick indices.
    keys=np.rint(hits*HZ).astype(int)
    hits=keys/HZ
    bounds=np.r_[hits[0]-durations[0],hits,hits[-1]+durations[-1]]
    t=np.arange(round((hits[-1]+c.finish)*HZ)+1)/HZ
    if kneel and t[-1]>10.86:raise ValueError('kneeling duration')
    dur=np.diff(bounds)
    idx=(np.searchsorted(hits,t,side='right')).clip(0,n)
    u=np.clip((t-bounds[idx])/dur[idx],.0,1.)
    # Anticipation and final unloading have only part of a swing.
    # The first and last hit use the same stroke field as the repeated hits.
    intro=t<hits[0];outro=t>=hits[-1]
    ease=.029
    p0=.264+ease*np.logaddexp(.0,((t-bounds[0])/dur[0]-.264)/ease)
    p1=.386-ease*np.logaddexp(.0,(.386-(t-hits[-1])/dur[-1])/ease)
    u=np.where(intro,p0,np.where(outro,p1,u)).clip(.0,1.)
    u[keys]=.0
    active=phase(t,hits[0]-.311,hits[-1]+.21,rise=min(.823,hits[0]-.352),fall=min(.894,c.finish-.23))
    dy=np.zeros_like(t)
    for sample in hits:
        inc=smoother(t,sample-.006,sample+.038)
        dy+=c.depth*inc/n
    # Do not change the plane on which the final end of the tool rests.
    heading=xyz(np.pi*.5 if flat else .0,.0,.0)
    normal=heading[:,2]
    base={'bench':[.216,.886,.566],'ground':[.169,.138,.628],
      'low_wall':[.051,.821,.553],'high_wall':[.089,1.432,.518]}[c.task]
    mark=np.array(c.target if c.target else [s*base[0],base[1],base[2]],float)
    point=mark+dy[:,None]*normal
    v=np.r_[amplitude,amplitude[-1]*.816][idx]
    ctrl=np.column_stack([dur[idx],v,np.full(len(t),float(flat)),np.full(len(t),float(kneel))])
    return Record(c=c,s=s,t=t,hits=hits,idx=idx,keys=keys,amplitude=v,phase=u,ctrl=ctrl,
        base=family,normal=normal,mark=mark,target=point,bench=bench,flat=flat,kneel=kneel,
        brace=active,plane=heading,n=len(t),sink=dy)
def relative(u):
    if u.c.model=='curve':
        # Comparison only. Match timing and requested clearance using an
        # elementary symmetric stroke with no learned in-between profile.
        a=np.sin(np.pi*u.phase)**2
        delta=np.zeros((u.n,36))
        delta[:,2]=-a*u.amplitude;delta[:,3]=-a*(.274+1.33*u.amplitude)
        delta[:,1]=a*u.amplitude*(.18 if u.flat else .37)
        delta[:,15]=-.061*a;delta[:,17]=.067*a
    else:delta=field.predict(u.ctrl,u.phase,u.c.model)
    assert np.isfinite(delta).all()
    u.delta=delta
    return delta
def implement(u):
    d=u.delta;c=u.c;s=c.hand
    a=u.brace;f=1.-a
    # Use the requested clearance independently of soft timing variation.
    v=(u.phase*(1.-u.phase))**2
    z=-d[:,2]
    scale=np.ones(u.n)
    for i in range(c.hits+1):
        use=(u.idx==i)
        if not use.any():continue
        if i<c.hits:
            m=np.max(z[use])
            if m>.03:scale[use]=np.clip(u.amplitude[use][0]/m,.691,1.482)
        else:scale[use]=1.
    z=np.maximum(.0,z*scale)
    # Move clear of the peg after the last hit. Before and after the
    # work interval the caller controls where the hand relaxes.
    dx=s*d[:,0];dy=d[:,1]
    dx+=f*(s*.077)
    dy+=f*(-.074 if u.flat else -.232)
    z+=f*(.053 if u.flat else .082)
    target=u.target+mv(u.plane,V(dx,dy,-z))
    # Keep all contacts oriented toward the work surface. Out-of-plane
    # components are retained from the skill, not from an individual strike.
    controls=getattr(u,'fit',{})
    beta=d[:,3]+np.clip(u.base[3]*.37,-.103,.085)+f*(-.183)+controls.get('pitch',.0)
    bank=s*(np.clip(.69*u.base[4],-.268,.259)+d[:,4])*(1.-.34*f)
    swivel=s*(d[:,5]+np.clip(.2*u.base[5],-.117,.113))
    bank=bank+s*controls.get('bank',.0)
    R=u.plane@xyz(beta,swivel,bank)
    tip=np.array([.0,c.shaft,c.face])
    P=target-mv(R,tip)
    u.tool=Rigid(P,R)
    u.expected=target;u.face=tip;u.swing=beta
    return u.tool
def free_motion(actor,u):
    """During approach to a nail the swing constrains the arm. In free
    flight a held tool travels with the grip, including at reach limits.
    Retain the commanded grip separately for evaluation of both errors.
    """
    w=35 if u.s>0 else 9
    g=actor.contacts[u.s]
    center=actor.at(w)+mv(actor.r[w],g.origin)
    miss=center-u.tool.center
    u.command=u.tool.center.copy()
    travel=length(u.expected-u.target)
    # Transition only outside of impact, as a function of distance.
    free=smoother(travel,.014,.083)*u.c.contact
    offset=free[:,None]*miss
    u.tool.center+=offset
    g.goal=u.tool.center.copy()
    u.expected+=offset
    u.free=offset
    u.command_axis=g.rod.copy()
    actual=mv(actor.r[w],g.local_rod)
    # Follow grip direction as well as position in free approach and
    # withdrawal. Preserve the learned impact arc around each strike.
    variance=angle(actual,g.rod)
    turn_weight=free*(1.-smoother(u.brace,.175,.947))
    turn_weight*=smoother(variance,1.9*RAD,8.*RAD)
    # Suppress turns toward the face if the cap is already in proximity.
    mid=actor.at(5)+mv(actor.r[5],[.0,.064,.018])
    radius=length(u.tool.point([0.,u.c.shaft,.0])-mid)-u.c.face
    turn_weight*=smoother(radius,.166,.261)
    if np.any(turn_weight>0.):
        toward=align(g.rod,actual)@u.tool.rotation
        u.tool.rotation=blend(u.tool.rotation,toward,turn_weight)
        g.rod=u.tool.direction(EY)
        u.expected=u.tool.point(u.face)
def _realize(c):
    from mallet_body import pose,connect
    u=clocks(c)
    from mallet_plan import plan,avoidance
    plan(u)
    relative(u);implement(u)
    if u.c.balance:
        from mallet_balance import load_profile
        load_profile(u)
    actor=pose(u)
    if u.c.balance:
        from mallet_balance import head
        head(actor,u)
    avoidance(actor,u)
    connect(actor,u)
    free_motion(actor,u)
    x=actor.finish()
    return Record(body=x,actor=actor,c=u.c,tool=u.tool,target=u.target,keys=u.keys,control=u)

def _brace_cost(q):
    from reach12 import palm_directions
    u=q.control;a=q.actor;s=-u.s;w=35 if s>0 else 9
    g=a.contacts[s]
    err=angle(palm_directions(s,a.r[w])[0],a.at(w)-a.at(w-1))/RAD
    dist=length(a.at(w)+mv(a.r[w],g.origin)-g.goal)
    mask=g.active>.962
    return max(.0,float(np.max(err))-32.71)+max(.0,float(np.max(dist[mask]))*1000.-9.5)*.37
def strike(c=None,**kwargs):
    """Compare whole-gesture support strengths. Never jump between them
    mid-stroke. The requested and actual weights are both exposed.
    """
    from dataclasses import replace
    if c is not None and kwargs:raise ValueError('provide Hammer or keywords')
    cfg=Hammer(**kwargs)if c is None else c
    q=_realize(cfg)
    if cfg.balance and cfg.stance=='trained':
        cost=_brace_cost(q)
        for scale in (.683,.347,.0):
            if cost<=.0001:break
            trial=_realize(replace(cfg,balance=cfg.balance*scale))
            value=_brace_cost(trial)
            if value<cost:q=trial;cost=value
    q.power=q.c.balance
    q.request=cfg
    return q
