"""Solve forward motion after toe-off. Preserve take-off and first support."""
from obstacle_phase13 import *
@dataclass
class ClearPass(SlipOver):
    advance:float=.874
    early:float=.73
    def check(self):
        super().check()
        if not .0<=self.advance<=1. or not .0<=self.early<=1.:raise ValueError('Movement fractions in [0,1] required')
        return self
def bounded(delta,limit,i,k,hz,jerk):
    # Whole-swing minimisation. End-point position, take-off and contact
    # are fixed by padding the motion before and after with zero offsets.
    w=np.arange(i+1,k)
    r=np.arange(i-2,k+3)
    A=operators(len(r),hz,jerk)
    b=np.zeros(len(A));b[:len(r)]=delta[r]
    usable=w[limit[w]>.0001]
    x=np.zeros_like(delta)
    if len(usable):
        Z=A[:,usable-i+2]
        x[usable]=lsq_linear(Z,b,bounds=(.0,limit[usable]),method='bvls',tol=1.e-9).x
    return x
def release_swing(x,a):
    q=a.q
    if not q.advance or a.field is None:return x
    p,r=fk(x);t=a.t;h=q.hz
    f=a.foot[1];j=f.j;i=f.start;k=f.end
    b=p[j];axis=unit((b[k]-b[i])*[1.,.0,1.])
    u=(t-f.t0)/(f.t1-f.t0)
    progress=dot(b-b[i],axis)
    stride=progress[k]
    path=step_profile(a.field.feet[1],u)
    window=smoother(u,.0,.172)*(1.-smoother(u,.47,.741))
    desired=np.maximum(.0,path[:,0]*stride-progress)
    lead=np.max(window*desired)
    weight=ease(lead,.057,.193)*q.advance*q.model
    if weight<1e-5:return x
    # Lift a few centimetres earlier if an unusual slowing step would
    # otherwise force a knee to extend before flexing.
    A=length(L[j-1]);B=length(L[j]);hip=p[j-2]
    phase=np.clip((u-.04)*3.7,.0,1.)
    theta=angle(p[j-1]-hip,b-p[j-1])
    lo=np.maximum(theta[i],path[:,3]-.182)
    dist2=A*A+B*B+2.*A*B*np.cos(np.clip(lo,.192,1.848))
    vertical=hip[:,1]-np.sqrt(np.maximum(.0,dist2-length(flat(b-hip))**2))
    prefer=np.clip(vertical-b[:,1],.0,.067)
    rising=weight*q.early*smoother(u,.0,.18)*(1.-smoother(u,.274,.482))
    lift=smooth(prefer*rising,.031*h)*smoother(u,.0,.105)*(1.-smoother(u,.46,.611))
    # Limit horizontal advance until all low toe markers can safely clear
    # the near edge. Check samples around each frame, including turns.
    mesh=sole_area(p,r,j)+lift[:,None,None]*EY
    fine=np.linspace(-.665,.665,max(5,int(np.ceil(272./h))))
    g=CubicSpline(t,mesh)(t[:,None]+fine[None,:]/h)
    z=g[...,2];y=g[...,1]
    low_front=(y<q.high+min(.022,.843*q.clearance))&(z<q.width*.42)
    limit=np.min(np.where(low_front,-.007-z,.31),axis=(1,2))
    room=np.clip(limit/max(.5,axis[2]),.0,.302)
    # An amount proportional to height alone would also change flat
    # steps. Only recover time which the old horizontal path delayed.
    shift=bounded(np.minimum(.318,desired)*weight*window,room,i,k,h,.039)
    change=shift[:,None]*axis+lift[:,None]*EY
    goal=b+change
    rephase(p,r,j,goal)
    a.trailing=NS(lift=lift,shift=shift,weight=weight)
    return key_motion(x,r,j,(t>f.t0)&(t<f.t1))
def clear_pass(cfg,debug=False,model=None,arms=None):
    q=ClearPass(**cfg)if isinstance(cfg,dict)else cfg
    x,a=close_route(q.check())
    x=reshape(x,a,model)
    x=ankle_roll(x,a)
    x=release_swing(x,a)
    # A release can bring the actual crossing forward by several frames.
    if hasattr(a,'trailing'):
        p,r=fk(x,False);j,i,k=a.steps[-1]
        a.foot[-1].at=cross_marks(a,sole_area(p,r,j),j,i,k).at
    x=centered(x,a)
    x=arm_balance(x,a,arms)
    y=finish_step(x,a);a.command=q
    return (y,a)if debug else y
