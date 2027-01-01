"""Anticipated step over a low strip in one forward gait.
Both directions are in a single frame, with a continuous foot trajectory
at the leading and trailing edges. Supports are preserved."""
from low_bar13 import *
from stride_room13 import predict,step_profile,response as read_posture
from scipy.optimize import nnls,lsq_linear
from functools import lru_cache
@dataclass
class RoomStep(StepOver):
    timing:float=.382
    arc:float=.713
    schedule:float=.731
    upper:float=.0
    model:float=1.
    effort:float=.97
    room_time:float=.0
    def check(self):
        super().check()
        if any(not .0<=p<=1. for p in (self.arc,self.schedule,self.upper,self.model,self.room_time)):raise ValueError('Use fractional controls')
        if not .45<=self.effort<=1.6:raise ValueError('Knee softness outside range')
        return self
def stance_field(x,a,w):
    t=a.t;q=a.q
    ground=a.ground
    pace=a.mover.v[a.mover.window]
    start=pace[ground.before.load];end=pace[ground.after.load]
    stride=ground.fromEdge+ground.toEdge+q.width
    need=q.high+.31*q.clearance
    return predict(w,start,end,stride,need)if q.model>0. else None
@lru_cache(96)
def operators(n,hz,sigma):
    k=np.eye(n)
    rows=np.vstack((k,np.diff(k,n=2,axis=0)*(sigma*hz)**2,
                    np.diff(k,n=3,axis=0)*(.618*sigma*hz)**3))
    return rows
def solve_flex(original,required,desired,i,k,hz,softness):
    # Anchor both first-order departures to the same knee track. The
    # active part spans the whole free swing, not just the collision point.
    if k-i<4 or i<2 or k>=len(desired)-2:raise ValueError('Insufficient unconstrained steps')
    lag=2
    use=slice(i-lag,k+lag+1)
    src=original[use]
    want=desired[use]
    minimum=required[use]
    free=np.arange(lag+1,len(src)-lag-1)
    M=operators(len(src),hz,.052*softness)
    lower=src.copy();lower[free]=minimum[free]
    rhs=-(M@lower)
    rhs[:len(src)]+=want
    A=M[:,free]
    try:inc=nnls(A,rhs,maxiter=40*len(free))[0]
    except RuntimeError:inc=lsq_linear(A,rhs,bounds=(0.,np.inf),method='bvls',tol=1e-10).x
    result=original.copy()
    result[i+1:k]=inc+lower[free]
    return result
def foot_field(x,a,p,r,j,i,k,lead,weight,settings=None):
    q=a.q;t=a.t;hz=q.hz
    g=sole_area(p,r,j)
    window=cross_marks(a,g,j,i,k)
    duration=t[k]-t[i]
    u=np.clip((t-t[i])/duration,.0,1.)
    section=(t>t[i])&(t<t[k])
    ik=np.arange(i+1,k)
    intensity=ease(q.high,.025,.222)
    region=16.*u**2*(1.-u)**2
    short=(window.at-t[i])/duration
    pos=.517 if lead else .47
    # Bring the leading foot forward earlier. Hold the trailing foot back
    # a little longer while it is lifting away from its original stance.
    move=np.clip(short-pos,-.239,.239)*q.schedule*(.575+.175*intensity)
    adjusted=u+move*region
    if q.room_time:
        ratio=1.-u if not lead else u
        requested=np.clip(1.059*abs(move)+.032*intensity,.006,.183)
        pulse=smoother(ratio,0.,.524)*(1.-smoother(ratio,.568,1.))
        shifted=u+requested*(1. if lead else -1.)*pulse
        amount=q.room_time*(.36+.64*intensity)
        adjusted=mix(adjusted,shifted,amount)
    new_t=t+duration*(adjusted-u)
    root=p[j-2]
    ankle=p[j]
    pos0=CubicSpline(t,ankle)(new_t)
    reserve_time=float(getattr(q,'reserve_time',0.))
    if reserve_time:
        # In a narrow footprint corridor allow time for the heel to
        # descend on the far side, or for the trailing toe to lift.
        T0=a.ground.toEdge if lead else a.ground.fromEdge
        slack=1.-ease(T0,.079,.246)
        need=reserve_time*(.16+.84*slack)*(.39+.61*intensity)
        side=1. if lead else -1.
        center=ankle[k]-ankle[i]
        shift=unit(center*[1.,0.,1.])
        # A shift along a short interval avoids a speed burst just
        # before the foot comes to rest. Contact ends are unaffected.
        xi=u if lead else 1.-u
        phase=smoother(xi,.241,.689)*(1.-smoother(xi,.694,.998))
        gap=np.clip(.837*max(.0,.189-T0)+.048,.0,.146)
        pos0+=shift*(side*need*gap*phase)[:,None]
    gain=q.model*q.arc
    alpha0=angle(p[j-1]-root,p[j]-p[j-1])
    look=mv(r[j],EZ)
    heading=yaw(look)
    pitch0=np.arcsin(np.clip(-look[:,1],-1.,1.))
    aim=np.interp(new_t,t,pitch0)
    contact_weight=smoother(u,.0,.219)*(1.-smoother(u,.783,1.))
    if weight is not None:
        arc=step_profile(weight,u)
        mix_z=contact_weight*gain
        aim+=(np.clip(arc[:,4],-.469,1.152)-aim)*mix_z*(.29 if lead else .521)
        aim-=np.clip(pitch0,-.074,.311)*mix_z*.37*float(lead)
    if q.room_time and lead:
        aim-=q.room_time*intensity*region*np.clip(aim+.061,.0,.298)*.622
    aim=mix(pitch0,aim,contact_weight)
    rotate=ry(heading)@xyz(aim-pitch0,.0,.0)@ry(-heading)
    r[j]=rotate@r[j];r[j+1]=rotate@r[j+1]
    p[j]=pos0.copy()
    p[j+1]=pos0+mv(r[j],L[j+1])
    sides=sole_area(p,r,j)
    # Sweep all samples between frames across the *finite width*. Use
    # nearby samples only over the beam. Keep the support floor fixed.
    sub=t[ik,None]+np.linspace(-.54,.54,max(4,int(np.ceil(253./hz))))[None,:]/hz
    field=CubicSpline(t,sides)(sub)
    d=field[...,2]
    dist=np.maximum(0.,np.maximum(-d,d-q.width))
    height=pos0[:,1]-sides[:,:,1].min(1)+.00136
    # Correct for the moving ankle reference inside a frame.
    ankle_sub=CubicSpline(t,pos0[:,1])(sub)[:,:,None]
    adapt=float(getattr(q,'guard_margin',0.))
    H=q.high+q.clearance
    if adapt:
        room=a.ground.toEdge if lead else a.ground.fromEdge
        # An edge is not an infinite ramp. Near a close foot plant, fit
        # a rounded boundary inside the actual space to the heel or toe.
        pad=min(.019+.04*H,.417*room)
        span=np.clip(.75*room-pad,.013,.046)
        soft=H*(1.-smoother(dist,pad,pad+span))
        bound=mix(np.maximum(.0,H-2.84*dist),soft,adapt)
    else:bound=np.maximum(.0,H-2.84*dist)
    demand=(bound+ankle_sub-field[:,:,:,1]).max((1,2))
    height[ik]=np.maximum(height[ik],demand)
    natural=np.interp(new_t,t,ankle[:,1])
    if weight is not None:
        benefit=(.39 if lead else .334)*gain
        natural=mix(natural,arc[:,5],benefit*contact_weight)
    lower=height
    pos0[:,1]=np.maximum(natural,lower)
    A=length(L[j-1]);B=length(L[j])
    dist2=length(flat(pos0-root))**2
    def flex(y):
        return np.arccos(np.clip((dist2+(y-root[:,1])**2-A*A-B*B)/(2*A*B),-1.,1.))
    require=flex(lower)
    typical=flex(pos0[:,1])
    if weight is not None:
        typical=mix(typical,np.clip(arc[:,3],.23,2.11),.454*gain*contact_weight)
    desired=np.maximum(require,typical)
    # The new path starts and ends on the original foot supports.
    final=solve_flex(alpha0,require,desired,i,k,hz,q.effort)
    amt=A*A+B*B+2.*A*B*np.cos(final)
    target=p[j].copy()
    target[:,1]=root[:,1]-np.sqrt(np.maximum(.013,amt-dist2))
    dual=float(getattr(q,'cartesian',0.))
    if dual:
        # A common reason for a high knee at a long reach is that the
        # vertical Jacobian of the leg is small there. Project the same
        # constraints in ground coordinates as well as knee space.
        longitudinal=length(flat(target-root))
        cap=np.maximum(.092,(A*A+B*B+2.*A*B*np.cos(.151))-longitudinal**2)
        safe=root[:,1]-np.sqrt(cap)
        line=solve_flex(ankle[:,1],np.maximum(lower,safe),np.maximum(natural,lower),i,k,hz,.841*q.effort)
        extra=target[:,1]-line
        core=(t>t[i])&(t<t[k])
        crowd=ease(np.max(extra[core]),.024,.164)
        intensity=dual*(.265+.735*crowd)
        target[:,1]=mix(target[:,1],line,intensity)
    target[~section]=ankle[~section]
    p[j]=ankle
    rephase(p,r,j,target)
    out=key_motion(x,r,j,section)
    a.foot.append(cross_marks(a,sides,j,i,k))
    a.foot[-1].desired=desired
    a.foot[-1].theta=final
    a.foot[-1].lower=lower
    a.foot[-1].height=target[:,1]-ankle[:,1]
    return out
def reshape(x,a,model):
    q=a.q;field=stance_field(x,a,model)
    p,r=fk(x);y=x
    a.foot=[];a.field=field
    for u,(j,i,k)in enumerate(a.steps):
        pred=field.feet[u]if field is not None else None
        y=foot_field(y,a,p,r,j,i,k,u==0,pred)
    return y
def centered(x,a):
    # Move the full scene's local origin to the actual crossing for an
    # angled approach. Never change the distance between any two poses.
    t=a.t
    pass_at=(a.foot[0].at+a.foot[1].at)*.5
    offset=np.interp(pass_at,t,x[:,0])
    result=x.copy()
    result[:,0]-=offset
    a.displacementX=offset
    return result
def step_over(cfg,debug=False,model=None):
    q=RoomStep(**cfg)if isinstance(cfg,dict)else cfg
    x,a=body_plan(q.check())
    y=reshape(x,a,model)
    y=centered(y,a)
    y=finish_step(y,a)
    return (y,a)if debug else y
