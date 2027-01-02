"""Shared object space and upper-body assists. No motion templates or file access."""
from dataclasses import dataclass
from types import SimpleNamespace as State
import numpy as np
from am import (L,EX,EY,EZ,ID,PI,RAD,HZ,V,mv,tr,unit,ry,length,flat,dot,angle,
                act,smooth,arr,vec,wrap,expv,rotvec,align,set_world_parent,smoother,blend,Rigid)
from control import shift_time

@dataclass
class Contact:
    actor: object
    sign: int
    local: object=(0.,0.,0.)
    active: object=1.
    low: float=.223
    high: float=.437
    weight: float=1.
    def arm_origin(self):
        if self.sign not in (-1,1) or self.high<=self.low or self.low<=0 or self.weight<=0:
            raise ValueError('bad arm or reach range')
        return self.actor.at(7 if self.sign<0 else 33)
    def offset(self,prop):
        return prop.direction(self.local)
    def reach(self,prop):
        goal=prop.point(self.local)
        return arm_error(goal-self.arm_origin(),self.low,self.high,self.actor.travel_yaw)

@dataclass
class Handle(Contact):
    """A rod can pass close to the forearm while the target is still reachable.

    Reserve enough elbow bend to keep fingers across the handle. The
    triangle uses virtual forearm length (elbow to grip, not wrist).
    The caller supplies the long axis in the object's coordinates.
    """
    axis: object=(0.,1.,0.)
    approach: float=44.
    def reach(self,prop):
        origin=self.arm_origin()
        vector=prop.point(self.local)-origin
        direction=unit(prop.direction(self.axis))
        j=9 if self.sign<0 else 35
        a,b=length(L[j-1]),length(L[j])+.054
        angle_from_rod=np.arccos(np.clip(np.abs(dot(unit(vector),direction)),0.,1.))
        swing=np.clip(self.approach*RAD-angle_from_rod,0.,.95)
        maximum=b*np.cos(swing)+np.sqrt(np.maximum(1e-6,a*a-(b*np.sin(swing))**2))
        high=np.clip(smooth(maximum,.054*HZ)-.007,self.low+.022,self.high)
        return arm_error(vector,self.low,high,self.actor.travel_yaw)

def arm_error(v,low,high,theta):
    """Signed displacement of shoulder toward target. Smooth onset at both limits."""
    d=length(v)
    bounded=act.limit(d,low,high,.012)
    direction=unit(v+mv(ry(theta),EZ)*(.038*(1.-smoother(d,.02,.09)))[:,None])
    return (d-bounded)[:,None]*direction

def shorten(v,cap):
    return v*np.minimum(1.,cap/np.maximum(length(v),1.e-7))[:,None]

def free_space(prop,contacts,*,budget=.095,lag=.087,iterations=5):
    """Adjust a movable prop in the intersection of the active hands' reach envelopes.
    No actor transforms change. Keep the existing path for fixed objects.
    """
    n=len(prop.center)
    if not contacts or budget<=0 or iterations<1:raise ValueError('invalid set of hands')
    rows=[]
    for c in contacts:
        if c.actor.n!=n:raise ValueError('object and actor clocks differ')
        rows.append((c,c.arm_origin()-c.offset(prop),np.clip(arr(c.active,n),0.,1.)*c.weight))
    x0=prop.center.copy();x=x0.copy()
    denom=np.maximum(np.sum([w for _,_,w in rows],axis=0),1.)
    fade=np.clip(np.max([np.minimum(1.,a/c.weight) for c,_,a in rows],axis=0),0.,1.)
    for i in range(iterations):
        force=np.zeros_like(x)
        for c,origin,w in rows:
            residual=arm_error(x-origin,c.low,c.high,c.actor.travel_yaw)
            force+=w[:,None]*residual
        x-=.84*force/denom[:,None]
        x=x0+shorten(x-x0,budget)
    delta=smooth(x-x0,HZ*lag)*fade[:,None]
    return Rigid(x0+delta,prop.rotation)

def assist(actor,contacts,*,travel=False,anticipate=.084,lag=.108,max_tilt=12.,max_sink=.084,max_sway=.051,max_roll=8.,collar=13.,settle=.0):
    """Anticipate fixed targets before solving hands.

    contacts is a list of (Contact, Rigid). Each contact is attached to the
    same actor. Use travel=True to preserve the horizontal pelvis trajectory.
    Returns signed residuals in metres so the author can decide on a step.
    """
    n=actor.n;theta=actor.travel_yaw;basis=ry(theta)
    rows=[]
    for c,p in contacts:
        if c.actor is not actor or len(p.center)!=n:raise ValueError('inconsistent actor clocks')
        if len(actor.targets):raise ValueError('assist before solving hands')
        w=np.clip(arr(c.active,n),0,1)*c.weight
        rows.append((c,p,w,mv(tr(basis),c.reach(p))))
    if not rows:raise ValueError('expected at least one active hand')
    start=actor.root.copy()
    total=np.maximum(1.,sum(r[2]for r in rows))
    need=sum(w[:,None]*e for _,_,w,e in rows)/total[:,None]
    # Translate coordinated changes of intention, not individual arm-swing impulses.
    def anticipatory(u):
        return shift_time(smooth(u,HZ*lag),anticipate)
    need=anticipatory(need)
    tx=np.clip(need[:,0],-.135,.135);ty=need[:,1];tz=np.clip(need[:,2],-.158,.167)
    side=np.zeros(n) if travel else np.clip(.47*tx,-max_sway,max_sway)
    fore=np.zeros(n) if travel else np.clip(.39*tz,-max_sway,max_sway)
    sink=np.clip(-ty*.89,0,max_sink*(.37 if travel else 1.))
    lean=np.clip(.95*(tz-fore)/(.291*RAD),-max_tilt*.72,max_tilt)
    roll=-np.clip(.86*(tx-side)/(.292*RAD),-max_roll,max_roll)
    if settle>0.:
        # Pressure limits should not create a pulse when the residual
        # touches a hard stop. Filter only the assistance, never the gait.
        side,fore,sink,lean,roll=[smooth(v,HZ*settle)for v in (side,fore,sink,lean,roll)]
    actor.support(side=side,down=sink,back=-fore,pitch=.34*lean,roll=.32*roll)
    actor.torso(bend=lean,roll=roll,head_retain=.76)
    if collar>0:
        for s,j in [(-1,6),(1,32)]:
            own=[(c,p,w) for c,p,w,e in rows if c.sign==s]
            if not own:continue
            shoulder=actor.at(j+1);pivot=actor.at(j)
            v=shoulder-pivot
            local_needs=sum(mv(tr(basis),c.reach(p))*w[:,None]for c,p,w in own)
            movement=mv(basis,anticipatory(local_needs))
            twist=shorten(rotvec(align(v,v+shorten(movement,.036))),collar*RAD)
            set_world_parent(actor.r,j,expv(twist)@actor.r[j])
    return State(root=actor.root-start,lean=lean,roll=roll,before=[length(e) for c,p,w,e in rows],
                 after=[length(c.reach(p)) for c,p,w,e in rows])
