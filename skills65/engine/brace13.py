"""Anticipatory strike. The loaded ankle must not pull an already extended
knee another few centimetres forward. Use the airborne leg's extension and
the contact angle to accept the braking step before spatial correction.
"""
from hold13 import *
from kin12 import RAD
@dataclass
class Pad:
    stop_trim:float=.495
    go_trim:float=.064
    turn:float=.67
    free:float=.773
    lock:float=.681
    compression:float=.38
    skew:float=.108

def cushion(a,b):
    hz=a.p.hz;t=a.t
    decal=np.zeros((2,len(t)))
    scale=np.ones(len(t));reaction=np.zeros(len(t))
    for s in a.stops:
        for r in [s.before,s.after]:
            if r is None:continue
            k=int(r.way>0);v=r.hi
            force=ease(v,1.68,3.671)
            if force<.001:continue
            u=t-r.tm
            if k:
                load=smoother(u,-.132,.132)*(1.-smoother(u,.527,.821))
                shift=np.exp(-.5*((u-.184)/.245)**2)
                trend=b.go_trim
            else:
                load=smoother(u,-.712,-.392)*(1.-smoother(u,.056,.323))
                shift=np.exp(-.5*((u+.173)/.204)**2)
                trend=b.stop_trim
            scale*=1.-shift*force*trend
            reaction+=force*shift
            decal[k]+=force*load
    a.forward_support*=scale
    a.brace13=np.clip(decal.sum(0),0.,1.)
    return np.clip(reaction,.0,1.)

def float_leg(a,f,gate,b):
    n=a.p.hz
    # The free heel can relax earlier when the next task is braking.
    # Apply a uniform local correction to the pitch and the toe hinge.
    free=smoother(f['lift'],.011,.16)*(1.-smoother(f['lock'],.433,.981))
    active=gate*free
    y=f['p'];toe=f['toe']
    h,z=rocker(y,toe)
    v=np.minimum(.0,1.406-y)
    alpha=smooth((v-.115*ease(y,.27,1.27))*active*b.turn,n*.026)
    f['p']+=alpha;f['toe']+=alpha
    roll,z1=rocker(f['p'],f['toe'])
    f['ank']+=mv(ry(f['yaw']),V(0.,roll-h,z1-z))
    f['explicit']=np.maximum(f['explicit'],.812*active)

def match_load(a,feet,r,b):
    n=a.p.hz;t=a.t;w=a.brace13;target=a.y_info['desired'].copy()
    # Smooth the *request* against support reach. Each footprint remains
    # fixed in world coordinates in the fully supported interval.
    top=a.y_info['top']
    threat=.014*np.logaddexp(0.,(target-top+.019)/.014)
    reaction=smooth(threat,n*.046)
    target-=w*b.compression*(reaction+np.minimum(.059,.42*threat))
    filtered=smooth(target,n*.041)
    target=mix(target,filtered,.81*w)
    for s in a.stops:
        if not hasattr(s,'hold_m10'):continue
        active=s.hold_m10
        aim=.876-s.press13+.22*(target-smooth(target,.086*n))
        aim=np.minimum(aim,a.y_info['top']-.009)
        goal=smooth(mix(target,aim,.883*active),.036*n)
        pos=a.root.copy();pos[:,1]=goal
        target=mix(target,goal,np.minimum(1.,1.36*active))
        for j,f in zip((69,83),feet):
            hip=pos+mv(r[1],L[j]);delta=f['ank']-hip
            A=length(L[j+1]);B=length(L[j+2])
            knee=np.arccos(np.clip((dot(delta,delta)-A*A-B*B)/(2*A*B),-.951,.983))
            f['bend']=mix(f['bend'],smooth(knee,.028*n),.86*active)
    pos=a.root.copy();pos[:,1]=target
    for j,f in zip((69,83),feet):
        hip=pos+mv(r[1],L[j]);delta=f['ank']-hip
        A=length(L[j+1]);B=length(L[j+2])
        knee=np.arccos(np.clip((dot(delta,delta)-A*A-B*B)/(2*A*B),-.951,.975))
        angle=.48*knee+.52*smooth(knee,.034*n)
        force=mix(b.free,b.lock,smoother(f['lock'],.12,.88))
        f['bend']=mix(f['bend'],angle,w*force)
    a.y_info['desired']=target
    joint_solve(a,feet,r[1])

def finish_catch(a,b):
    front=cushion(a,b)
    feet=[shoe(a,s)for s in (-1,1)]
    for f in feet:float_leg(a,f,a.brace13,b)
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    vertical(a,feet,r[1])
    mean=smooth(a.y_info['desired'],a.p.hz*.108)
    aim=.885-a.low_hip
    a.y_info['desired']+=a.lean_w*limit(aim-mean,-.089,.082,.016)*.63
    match_load(a,feet,r,b)
    solve_legs(a,feet,r)
    a.feet=feet
    torso(a,r)
    response(a,r)
    arms(a,r)
    a.world=r
    return fixq(from_world(a.root,r)[a.window].copy())
def press_and_leave(params=None,debug=False,*,model=None,adjust=None):
    q=Hold(**params) if isinstance(params,dict)else params or Hold()
    q.closed()
    if q.plan=='base':return course(q,debug)
    a=WaitMotion(q,templates()if model is None else model)
    x=finish_catch(a,adjust or Pad())
    if not np.isfinite(x).all():raise ArithmeticError('nonfinite brace')
    return (x,a)if debug else x
