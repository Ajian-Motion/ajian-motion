"""Retain the useful contact interval without driving an arm to a point.
Use a local tangent solution with smooth velocity around reach and release.
The travelling feet own the clock. No arm correction retimes the actor."""
from orchard13 import *
@dataclass
class ReachPass(ErrandArc):
    ease_in:float=.766
    ease_out:float=.781
    speed_cost:float=.698
    anchor:float=.641
    joint_cost:float=.718
    def check(self):
        super().check()
        if any(not .0<=k<=1. for k in (self.ease_in,self.ease_out,self.speed_cost,self.anchor,self.joint_cost)):
            raise ValueError('Use fractions for smoothing')
        return self
def repair_curve(x,t,h,keep,speed,duration,place):
    n=len(t)
    D2=np.diff(np.eye(n),2,axis=0)
    D3=np.diff(np.eye(n),3,axis=0)
    r=(h*duration)**4*(D2.T@D2)+(h*duration*.686)**6*(D3.T@D3)
    before=.0 if place else .69
    c=(.0 if place else -.017)
    center=1.+(3.+10.*keep)*np.exp(-.5*((t-c)/(.022+.014*keep))**2)
    center+=before*2.6*np.exp(-.5*((t-.079)/.056)**2)
    # The elbow's free travel is longer after a placement than after
    # a pickup. Adopt the arm swing over that remaining span.
    loss=(1.-.324*speed*smoother(abs(t),.023,.198))
    weight=center*loss
    w=slice(3,n-3)
    flat=x.reshape(n,-1)
    b=solve(r[w,w]+np.diag(weight[w]),-r[w]@flat,assume_a='pos')
    out=flat.copy()
    out[w]+=b
    return out.reshape(x.shape)
def fair_arm(a,f,g,amount):
    if amount<1.e-5 or not usable(g)or g.abort:return
    p=a.p;h=a.hz;w=wrist(f.s)
    turn=ease(g.speed,1.572,3.17)
    enter=.253 if g.place else g.attack+.197
    tail=max(.427,g.leave+.138)if g.place else .314
    lo=max(0,np.searchsorted(g.dt,-enter)-2)
    hi=min(len(a.t),np.searchsorted(g.dt,tail)+3)
    if hi-lo<12:return
    zone=slice(lo,hi)
    joints=[w-2,w-1,w]
    r=a.r
    x=np.stack([tr(r[par[j]][zone])@r[j][zone]for j in joints],axis=1)
    anchor,v=joint_chart(x)
    # A tangent turn larger than this belongs to a different sector.
    # Avoid shortening such a turn by choosing the wrong quaternion.
    if length(v).max()>2.83:return
    d=g.dt[zone]
    tau=.022+p.joint_cost*(.049 if g.place else .039)+.008*turn
    y=repair_curve(v,d,h,p.anchor,p.speed_cost,tau,g.place)
    shift=y-v
    rate=np.minimum(1.,.22/np.maximum(.0001,length(shift)))
    scale=amount*smoother(np.arange(len(d)),1.,4.)*smoother(np.arange(len(d))[::-1],1.,4.)
    if not g.place:scale*=.41+.59*turn
    delta=v+(scale[:,None]*rate)[:,:,None]*shift
    target=anchor@expv(delta)
    before=r[w][zone].copy()
    for i,j in enumerate(joints):
        r[j]=r[j].copy()
        r[j][zone]=r[par[j]][zone]@target[:,i]
    new=r[w][zone]@tr(before)
    for j in range(w+1,w+16):
        r[j]=r[j].copy()
        r[j][zone]=new@r[j][zone]
    g.angularShift=np.max(length(rotvec(tr(x)@target)))/RAD
def resolve_arc(a,f,net):
    info=approach(a,f,net)
    if info is None:return
    fair_arm(a,f,f.incoming,a.p.ease_in)
    if f.outgoing:fair_arm(a,f,f.outgoing,a.p.ease_out)
    return info
resolve_arc.prepare=guide_body
resolve_arc.loaded=occupied_hand
def solve_pass(base,jobs,net):return resolve_jobs(base,jobs,net,resolve_arc)
def arm_route(a,f,net):return resolve_arc(a,f,net)
arm_route.resolve=solve_pass
arm_route.switch=revise
def playing(p,debug=False,*,models=None):
    return delivery(p,debug,models=models,driver=arm_route)
def take_in_stride(p,debug=False,*,models=None):
    q=ReachPass(**p)if isinstance(p,dict)else p
    x,a=carry_order(q,True,models=models,route=playing)
    # The prior hand-off ramps start 14 ms before the event. A sample
    # can lie there at 72 or 90 Hz. Keep the object motionless until its
    # recorded touch, including when the player changes their mind.
    for f in a.trips:
        if not f.got:continue
        i=f.incoming.touch
        if i<1 or f.weight[i-1]==.0:continue
        f.weight[:i]=.0
        f.center[:i]=f.incoming.point
        f.rotation[:i]=ID
        obj=next(o for o in a.scene['objects']if o['name']==item_name(f))
        obj.update(object_motion(obj['name'],a.t,f.center,f.rotation,obj['blocks']))
    return (x,a)if debug else x
