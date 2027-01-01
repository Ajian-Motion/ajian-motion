"""Follow the learned acceleration only where an exit has room to advance.
Velocity constraints are conditioned on the preceding movement."""
from step_tangent13 import *
from freight13 import with_legs,combine,blend
from scipy.integrate import cumulative_trapezoid
def transfer(a,net=None,gain=.7,profile=.48,gate=.093,delay=.0,axis_tilt=.0):
    if not a.p.walk_off:return
    first,second=[s.peak+a.leave.t for s in a.leave.b.launch]
    q=a.p;t=a.t;h=a.hz;swing=second-first
    tau,line,d,rot=panel(t,smooth(a.root,.043*h),first,swing,np.sign(q.leave_turn))
    if d<.246 or swing<.29:return
    want=phase_reference(TAU,q.leave_turn,q.leave_speed,swing,d,net)
    vref=np.gradient(want[:,0],TAU)*d/swing
    vel=np.gradient(line[:,0],t)*d
    earlier=float(np.interp(-.285,tau,vel))
    begin=smoother(tau,-.69,-.076)
    active=smoother(tau,-.58,-.172)*(1.-smoother(tau,.666,1.313))
    # Estimate residual speed at lift-off. There may be no rest between
    # the withdrawal of the arm and the first foot leaving the surface.
    release=ease(earlier,.0,.31)
    target=np.interp(tau+delay,TAU,vref)
    gate0=smoother(tau,-.224,.338)
    start=np.maximum(.0,earlier-.041)
    target+=np.maximum(start-target,.0)*(1.-gate0)
    target=np.maximum(.0,target)
    source=smooth(vel,.138*h)
    desired=source+profile*(target-source)
    # Suppress only braking before the swing; the second step may
    # legitimately produce an impulse above the later cruise speed.
    taper=smoother(tau,.019,.816)
    desired=mix(np.maximum.accumulate(np.where(tau<-.36,0.,desired)),desired,taper)
    delta=(desired-vel)*active
    arc=cumulative_trapezoid(delta,t,initial=.0)
    pot=np.interp(.385,tau,arc)
    returned=np.interp(1.314,tau,arc)
    # Let part of the velocity difference be anticipated on the still
    # supported leg and the rest settle over the next step.
    back=.517*pot+.061*returned
    arc-=back*smoother(tau,-.885,-.243)
    arc-=(returned-back)*smoother(tau,.197,1.419)
    w=smoother(t,a.u+.135/a.fast,a.u+.421/a.fast)
    d=gain*smooth(.047*np.tanh(arc/.047),h*gate)*w
    gate1=smoother(tau,-1.004,-.683)*(1.-smoother(tau,1.262,1.686))
    gate1*=smoother(t,a.u+.044/a.fast,a.u+.209/a.fast)
    before=a.root.copy();original=a.r.copy()
    forward=rot[:,0]+axis_tilt*rot[:,1]
    a.root+=V(d*forward[0],.0*d,d*forward[1])
    a.cost+=with_legs(a,a.root)
    a.root=combine(before,a.root,gate1)
    for j in (69,70,71,72,83,84,85,86):
        a.r[j]=blend(original[j],a.r[j],gate1)
    a.assistPhase=d*gate1
