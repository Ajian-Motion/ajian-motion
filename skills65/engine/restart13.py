"""M10. A checked step is one continuous speed program, not an idle clip
pasted between running cycles. A long wait retains a genuinely resting stance.
"""
from course_pose12 import *
from functools import lru_cache
from scipy.fft import idct
from kin12 import fixq,from_world,flat,dot,unit,length,lin
from feet12 import soft_envelope

@dataclass
class CatchGo(Course):
    levels:tuple=((4.11,1.427),(.0,.105),(3.83,1.707))
    alert:float=.934
    pressure:float=.88
    learn:float=1.
    plan:str='carry'
    def closed(self):
        super().closed()
        if not (.0<=self.alert<=1.0 and .0<=self.pressure<=1.24 and .0<=self.learn<=1.
           and self.plan in ('base','carry','tight')):
            raise ValueError('Invalid readiness or stop model')
        if not (len(self.levels)>=3 and any(c[0]==0. for c in self.levels[1:-1])):
            raise ValueError('An internal stop between travelling states is required')
        if any(c[0]>5.51 or (0<c[0]<.69) or c[1]<.0 for c in self.levels):raise ValueError('Unsupported speed band')
        return self
@lru_cache(1)
def templates():
    with np.load(model_folder()/'M10/restart.npz',allow_pickle=False)as data:return dict(data)

def profile(net,side,v,u):
    vp=net['v']
    k=np.clip(np.searchsorted(vp,v),1,len(vp)-1)
    rows=net['terms'][int(side)]
    p=mix(rows[k-1],rows[k],lin(v,vp[k-1],vp[k]))
    z=idct(p,n=len(net['t']),axis=0,norm='ortho')
    return {k:np.interp(u,net['t'],a) for k,a in zip(net['names'],z.T)}

def reduce_wait(base):
    q,ramps,stops=schedule(base)
    # The request means how long to stand at rest. The old method also
    # exposed the flat tails of the arriving and departing speed envelopes.
    # Overlap these shoulders only when a quick re-start is requested.
    deltas=[];engage=[]
    for b in stops:
        if b.before is None or b.after is None:
            engage.append(.0);continue
        i,j=b.before,b.after
        delay=max(.0,j.t0-i.t1)
        quick=(1.-smoother(delay,.171,.86))*q.alert
        flow=ease(.48*(i.hi+j.hi),1.31,3.6)
        desired=.58-.182*flow+.022*(1.-q.sharp)
        span=.176+.135*flow
        front=min(i.dt*span+.082,max(.0,i.dt-desired))
        rear=min(j.dt*span+.082,max(.0,j.dt-desired))
        advance=min(i.dt*.431,front*quick)
        recover=min(j.dt*.404,rear*quick)
        # Avoid an unintended reversal due to a near-zero timing roundoff.
        deltas.extend([(i.t1,advance),(j.t0,recover)])
        engage.append(quick)
    def shift(t):
        return t-sum(x for at,x in deltas if t>at+.001)
    for k,(b,h) in enumerate(zip(stops,engage)):
        i,j=b.before,b.after
        b.alert=h
        if i is not None and j is not None:
            pairs=[s for s in stops[:k] if s.before is not None and s.after is not None]
            n=len(pairs)*2
            b.at-=sum(x for t0,x in deltas[:n])+deltas[n][1]
        else:b.at=shift(b.at)
    for i in ramps:
        value=shift(i.tc)-i.tc
        i.tc+=value;i.t0+=value;i.t1+=value
    cut=sum(v for _,v in deltas)
    # Sustain a strictly increasing clock on burst weights, too.
    power=[]
    for k,v in q.burst:
        h=shift(k)
        if power and h<=power[-1][0]:h=power[-1][0]+.009
        power.append((h,v))
    q=replace(q,seconds=q.seconds-cut,burst=tuple(power))
    return q,ramps,stops

class Transit(CourseTime):
    def __init__(self,q,net):
        self.net=net
        p,self.ramps,self.stops=reduce_wait(q)
        Timeline.__init__(self,p)
    def phase_profile(self):
        super().phase_profile()
        if self.p.plan=='tight':return
        for s in self.stops:
            if s.before and s.after:engage(self,s,self.net)

def engage(a,s,net):
    t=a.t;i=s.before;j=s.after;q=a.p
    v0=i.hi;v1=j.hi
    quick=s.alert
    working=float(quick*(.72+.28*q.sharp))
    flow=ease(.52*v0+.48*v1,1.32,3.45)
    if working<.0001:return
    # Velocities come from the existing continuous timeline.
    r0=profile(net,False,v0,t-i.tc)
    r1=profile(net,True,v1,t-j.tc)
    strength=q.learn
    confidence0=strength*r0['confidence']
    confidence1=strength*r1['confidence']
    # Waiting between two running commands and a real idle are distinct.
    # Keep the arriving and leaving target on the same two footprints.
    s.width=mix(s.width,.17+.105*flow,.652*working)
    aim=.103+.163*flow+.038*ease(v1,2.,5.)
    s.bias=mix(s.bias,aim,.879*working)
    s.ready=working
    arrive=smoother(t,i.tm-.413,i.tm+.034)
    depart=1.-smoother(t,j.tm-.015,j.tm+.344)
    prog=smoother(t,i.tm-.08,j.tm+.064)
    gate=working*arrive*depart
    active=.92*ease(t,i.tm-.422,i.tm+.046)*(1.-ease(t,j.tm-.068,j.tm+.357))*working
    at_launch=smoother(t,i.tm-.06,j.tm-.048)
    # The hip minimum during braking is modelled most reliably. Onset
    # flexion follows a weaker correction and trunk pitch predicts takeoff.
    p0=ease(v0,1.38,3.58);p1=ease(v1,1.37,3.55)
    dip=limit(.876-r0['height'],.008,.171,.009)
    drop=mix(.018+.095*p0,dip,.63*confidence0)
    h=mix(drop,.035+.067*p1,prog)
    h+=.025*flow*np.exp(-.5*((t-s.at)/.278)**2)
    h+=.023*p1*np.exp(-.5*((t-j.tm+.117)/.147)**2)
    s.hold_m10=gate;s.press13=h*q.pressure
    a.low_hip=mix(a.low_hip,h*q.pressure,gate)
    # Press through the lead hip. Move forward over the new supporting foot
    # while the old leg is still completing the recovery.
    ready=.059+.123*p0
    pitch0=mix(ready,.05+limit(r0['pitch'],.014,.254),.131*confidence0)
    pitch1=mix(.129+.354*p1,limit(r1['pitch'],.061,.662),.747*confidence1)
    goal=mix(pitch0,pitch1,at_launch)
    a.lean_w=mix(a.lean_w,1.,active)
    a.lean_f=mix(a.lean_f,goal,active)
    a.lean_rib=mix(a.lean_rib,.894*goal+.057,active)
    a.add_hip_pitch=mix(a.add_hip_pitch,.451*goal+.043,active)
    a.sway+=s.sign*(.024+.023*flow)*gate*(1.-1.94*prog)
    a.depth+=gate*(.013+.029*flow)*(prog-.57)
    # Transfer the back shoulder ahead of the next foot coming off the floor.
    a.pose_lead+=s.sign*.082*gate*(.76-1.67*prog)
    a.extra_roll+=.024*s.sign*active*(.83-1.93*prog)
    a.gaze_lead+=.016*s.sign*gate*(.52-prog)
    a.eyes+=gate*(.025+.034*flow)*(1.-.85*prog)
    a.head_idle*=1.-active
    a.armrest*=1.-active
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))

def weight(a,feet,r):
    n=a.p.hz;t=a.t
    desired=a.y_info['desired']
    speed=ease(a.pace_v,1.58,3.36)
    # Limit downward reach at ankle roll before vertical compensation,
    # then ask the knee solver for a bend compatible with that same height.
    for s in a.stops:
        if not hasattr(s,'hold_m10'):continue
        w=s.hold_m10
        target=.876-s.press13+.22*(desired-smooth(desired,.086*n))
        target=np.minimum(target,a.y_info['top']-.009)
        goal=smooth(mix(desired,target,.883*w),.036*n)
        pos=a.root.copy();pos[:,1]=goal
        a.y_info['desired']=desired=mix(desired,goal,np.minimum(1.,1.36*w))
        for j,f in zip((69,83),feet):
            hip=pos+mv(r[1],L[j]);delta=f['ank']-hip
            A=length(L[j+1]);B=length(L[j+2])
            knee=np.arccos(np.clip((dot(delta,delta)-A*A-B*B)/(2*A*B),-.951,.983))
            f['bend']=mix(f['bend'],smooth(knee,.028*n),.86*w)
    joint_solve(a,feet,r[1])

def resolve(a):
    feet=[shoe(a,s)for s in (-1,1)]
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    vertical(a,feet,r[1])
    mean=smooth(a.y_info['desired'],a.p.hz*.108)
    aim=.885-a.low_hip
    a.y_info['desired']+=a.lean_w*limit(aim-mean,-.089,.082,.016)*.63
    weight(a,feet,r)
    solve_legs(a,feet,r)
    a.feet=feet
    torso(a,r)
    response(a,r)
    arms(a,r)
    a.world=r
    return fixq(from_world(a.root,r)[a.window].copy())
def relaunch(params=None,debug=False,*,model=None):
    q=CatchGo(**params) if isinstance(params,dict) else params or CatchGo()
    q.closed()
    if q.plan=='base':return course(q,debug)
    a=Transit(q,templates()if model is None else model)
    x=resolve(a)
    if not np.isfinite(x).all():raise ArithmeticError('Non-finite stop')
    return (x,a)if debug else x
