"""I9 | Plan load, first support, route, and set-down in a single clock.
Pitch, yaw and stance are body-relative. No archived poses are accepted.
"""
from crate12 import *
from kin12 import *
from dataclasses import replace,asdict
from copy import copy
from types import SimpleNamespace as NS
from shoe_yaw13 import depart_field,turn_markers,turn_phases,drive

@dataclass
class Freight(Crate):
    # Turn away from the pickup as the first foot swings. The bend
    # along the route is additive, and uses the earlier 'turn' parameter.
    departure:float=None
    bends:tuple=()
    kind:str='box'
    response:float=1.
    delay:float=.0
    take_inset:float=.0
    put_inset:float=.0
    inbound:float=.0
    entry_speed:float=1.229
    approach_turn:float=.0
    walk_off:float=.0
    leave_turn:float=107.
    leave_speed:float=1.263
    release:float=1.
    def closed(self):
        # Keep the old range for a stationary lift. A shelf above ground
        # is permitted with a route that leaves the shelf to the side.
        if self.kind not in ('box','tray'):raise ValueError('unknown load geometry')
        if self.travel:
            if self.travel<.64:raise ValueError('leave room for the first and final step')
            if self.departure is None:
                side=-1 if self.lead=='left'or (self.lead=='auto'and self.turn<0.)else 1
                incoming=side*92. if self.height>0 else .0
            else:incoming=float(self.departure)
            if not (abs(incoming)<.001 or 43.<=abs(incoming)<=142.):
                raise ValueError('departure angle outside the calibrated turn')
            if self.height>0 and abs(incoming)<74.:
                raise ValueError('use a side departure to clear a shelf')
            if self.bends and self.turn:raise ValueError('choose a simple bend or a route')
            if self.bends:
                v=np.asarray(self.bends,float)
                if v.ndim!=2 or v.shape[1]!=2 or not 2<=len(v)<=16 or not np.isfinite(v).all():raise ValueError('bend list')
                if v[0,0]<0. or v[-1,0]>1. or not np.all(np.diff(v[:,0])>0.) or abs(v[0,1])>.001:
                    raise ValueError('route fractions must increase from the entrance')
                if np.max(abs(v[:,1]))>150.:raise ValueError('bend range')
        elif self.departure or self.bends:raise ValueError('use turn alone when stationary')
        else:incoming=.0
        if not .0<=self.response<=1. or not .0<=self.delay<=1.66:raise ValueError('blend or wait outside range')
        if self.height>1.16 or self.height+self.grip*self.size>1.317:raise ValueError('high support above range')
        if self.kind=='tray' and self.width<.269:raise ValueError('tray width')
        if not .0<=self.release<=1.:raise ValueError('arm recovery must be in [0,1]')
        if self.walk_off:
            if self.finish=='hold':raise ValueError('put the load on a surface or hand it over before leaving')
            if not .65<=self.walk_off<=8. or not 71.<=abs(self.leave_turn)<=179.9 or not .691<=self.leave_speed<=1.61:
                raise ValueError('walk-off time, angle or speed outside limits')
        if self.inbound:
            if self.height<.0:raise ValueError('approach requires an object to lift')
            if not .45<=self.inbound<=4.81 or not .673<=self.entry_speed<=1.754 or abs(self.approach_turn)>108.:
                raise ValueError('approach travel, pace or turn out of bounds')
        elif self.approach_turn:raise ValueError('approach_turn needs inbound movement')
        if not (.0<=self.take_inset<=.214 and .0<=self.put_inset<=.214):
            raise ValueError('insets from shelf edge must be within 21.4 cm of the default grip')
        if self.take_inset and self.height<.348:raise ValueError('inset requires a pickup shelf')
        if self.put_inset and (self.destination<.348 or self.finish!='put'):raise ValueError('inset requires a receiving shelf')
        check=replace(self,height=.0 if self.travel and self.height>0. else self.height)
        Crate.closed(check)
        return replace(self,departure=incoming)

def feet_copy(feet):
    return [{k:v.copy()if isinstance(v,np.ndarray)else v for k,v in f.items()}for f in feet]
def clone_state(a):
    b=copy(a)
    b.feet=feet_copy(a.feet)
    b.r=a.r.copy()
    b.pre=a.pre.copy()
    b.root=a.root.copy()
    return b
def swing_pulse(foot,t,hz,reverse=False):
    # First substantial moving interval. Detect foot motion in this
    # generated gait, never assume a particular contact frame.
    v=length(np.gradient(smooth(flat(foot['ank']),.029*hz),t,axis=0))
    if reverse:v=v[::-1]
    m=np.where(v>.376)[0]
    if not len(m):raise ValueError('no travelling step')
    i=int(m[0]);e=i+int(round(.513*hz))
    k=i+int(np.argmax(v[i:e]))
    at=max(.147,.105*v[k]);lo=k;hi=k
    while lo>0 and v[lo-1]>at:lo-=1
    while hi<len(v)-1 and v[hi+1]>at:hi+=1
    l=max(lo,k-round(.39*hz));r=min(hi,k+round(.397*hz))
    s=slice(l,r+1)
    c=float(np.sum(v[s]*t[s])/v[s].sum())
    if reverse:return NS(first=t[-1]-t[r],peak=t[-1]-c,last=t[-1]-t[l],s=foot['s'])
    return NS(first=t[l],peak=c,last=t[r],s=foot['s'])
def active_soles(feet,t,h):
    start=sorted([swing_pulse(f,t,h)for f in feet],key=lambda m:m.peak)
    end=sorted([swing_pulse(f,t,h,True)for f in feet],key=lambda m:m.peak)
    return start,end
def timing(q):
    grab=q.height>=0.
    p0=q.height+q.size*q.grip if grab else 1.
    pace=q.pace*(1.025-.072*q.load);hz=q.hz
    dt=1./pace
    low=1.-ease(p0,.27,.747)
    elapsed=.793+.139*ease(p0,.798,1.243)+.051*q.load
    c=round((q.before+elapsed*dt)*hz)/hz if grab else -20.
    first=.247+.121*q.load+.047*low+.072*ease(abs(q.departure),74.,135.)
    start=(c+first*dt if grab else q.before)+q.delay
    end=q.after+dt*(1.26 if q.finish=='put'else .916 if q.finish=='give'else .0)
    return c,start,end,pace
def transport_clock(q):
    if not q.travel:
        a=lift_clock(q)
        a.launch=[];a.stop=[];a.walking=False;a.depart=.0
        a.weight_turn=.0;a.side_open=a.left
        return a
    c,start,tail,pace=timing(q)
    pick=q.height>=.0
    offset=q.size*q.grip
    load=q.load;h=q.hz
    # Default first step points into the turn. During a straight start
    # it is the unweighted leg opposite to the one put by the object.
    handside=(1 if q.lead=='right'or(q.lead=='auto'and q.turn>=0.)else -1)
    if q.departure:
        open_side=1 if q.departure>0.else -1
        if q.lead=='auto':handside=open_side
    else:open_side=-handside if pick else handside
    goal=q.destination+offset
    width=.208+.035*load+.012*ease(q.width,.36,.49)
    turns=tuple(tuple(map(float,v))for v in q.bends)
    if q.turn:
        turns=((.0,.0),(.164,.024*q.turn),(.491,.513*q.turn),(.853,.966*q.turn),(1.,q.turn))
    walk=Course(stance=width,hz=h,seed=q.seed,life=q.life*.859,
            levels=((.0,start),(q.speed,q.travel),(.0,tail)),turns=turns,
            left_lead=open_side<0,readiness=.782,pickup=.834+.077*load,
            stride_width=1.+.226*load,brake=.911+.084*load,tempo=1.+.039*load)
    x,b=course(walk,True)
    ti=b.window;t=b.t[ti];initial=b.h[ti].copy()
    pre={j:r[ti]for j,r in b.world.items()}
    feet=[{**{k:np.broadcast_to(f[k],len(b.t))[ti].copy()for k in ('yaw','pole','p','toe')},
               'ank':f['ank'][ti].copy(),'s':f['s']}for f in b.feet]
    for f in feet:f['pole']+=initial
    steps,stop=active_soles(feet,t,h)
    arrive=b.ramps[-1].t1
    # Locate the support transfer during deceleration.
    release=arrive+(.301+.104*load)/pace
    if q.finish=='give':release=arrive+.221/pace
    off=round(release*h)/h if q.finish!='hold'else t[-1]+27.
    middle=t[np.argmin(abs(initial-initial[-1]*.5))]
    return NS(p=q,walking=True,hz=h,t=t,h=initial.copy(),pre=pre,r=pre.copy(),left=handside,
        zero=t*0.,load=load,root=x[:,:3].copy(),before=x,feet=feet,c=c,u=off,fast=pace,
        pick=pick,put=q.finish=='put',give=q.finish=='give',offset=offset,
        lift=max(.0,q.height)+offset,goal=goal,go=start,mid=middle,arrive=arrive,
        path=initial,launch=steps,stop=stop,depart=q.departure*RAD,weight_turn=1.,side_open=steps[0].s,
        fraction=(b.s[ti]-b.s[b.pad])/max(.001,b.route_length))
