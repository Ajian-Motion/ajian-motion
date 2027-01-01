"""Adjust planned ground anchors before leg IK. Every stance has one translation.
The set of reachable placements shrinks when the exit accelerates behind the
plant. Choose an earlier recovery and allow ankle roll rather than overreach.
"""
from inside_step13 import *
@dataclass
class Cushion(Balance):
    reserve:float=.49
    follow:float=.923
    swing_height:float=.021
    fast_step:float=.65
    narrow:float=.253
    unload:float=.061
    refit:float=.84
    gentle:float=.028

def settle_ankle(a,R,f,b):
    q=a.request;d=a.cut;t=a.t;n=q.hz;u=d.u;v=d.fast;sign=f['s']
    angle=f['yaw'];side=69 if sign<0 else 83
    dy=d.dip
    anchor=f['ank']
    root=a.root+mv(R,L[side])
    floor=.841-.038*d.fast-dy
    root[:,1]+=floor
    axis=V(np.sin(angle),0,np.cos(angle))
    # Estimate reach at ankle roll, including trailing toe-off. The largest
    # pre-IK error gets priority. A flexed loaded knee gives space to rebound.
    intervals=f['anchors13']
    fixes=[]
    for i,j,h,c,point,angle,w in intervals:
        if w<.005:
            fixes.append(EZ*.0);continue
        # Add one heel-roll interval on each side of the stationary section.
        sl=slice(max(i-int(.019*n+.5),0),min(j+1+int(.026*n+.5),len(t)))
        delta=anchor[sl]-root[sl]
        maxlen=LEG*np.cos(.5*b.reserve)
        target=np.sqrt(np.maximum(.041,maxlen*maxlen-delta[:,1]**2))
        adjust=np.array([.0,.0,.0])
        for _ in range(4):
            err=delta+adjust
            err[:,1]=.0
            diff=length(err)-target
            k=np.argmax(diff)
            if diff[k]<=.0:break
            gain=.82
            adjust-=unit(err[k])*diff[k]*gain
        dist=length(adjust)
        cap=.14-.029*d.sharp*(sign==d.land)
        adjust*=np.minimum(1.,cap/np.maximum(.00001,dist))
        fixes.append(adjust*b.follow*w)
    shift=np.zeros_like(anchor)
    for (i,j,*etc),z in zip(intervals,fixes):shift[i:j+1]=z
    for k,(prev,nxt)in enumerate(zip(intervals,intervals[1:])):
        i,j=prev[1],nxt[0]
        if j<=i+1:continue
        phase=np.linspace(.0,1.,j-i+1)[1:-1]
        field=smoother(phase)
        shift[i+1:j]=mix(fixes[k],fixes[k+1],field[:,None])
    f['replant']=shift
    f['ank']=anchor+shift

def relieve_air(a,R,f,b):
    # Shorten the airborne leg smoothly. An abrupt switch at lock release can
    # reverse knee velocity within 1-2 frames, even when the ankle path looks good.
    q=a.request;d=a.cut;n=q.hz;u=d.u;s=f['s']
    j=69 if s<0 else 83
    active=d.active
    t=a.t
    free=np.zeros_like(t)
    raise_to=np.zeros_like(t)
    intervals=f['anchors13']
    for prev,nxt in zip(intervals,intervals[1:]):
        i,j0=prev[1],nxt[0]
        sl=slice(i,j0+1)
        swing=(t[sl]-t[i])/max(.0001,t[j0]-t[i])
        part=smoother(swing,.0,.355)*(1.-smoother(swing,.673,1.))
        free[sl]=part
        raise_to[sl]=np.sin(np.pi*swing)**2
    c=f['ank'].copy()
    delta=f['ank']-a.root-mv(R,L[j])
    goal=.842-.038*d.fast-d.dip
    required=np.maximum(.0,goal+.002-delta[:,1])
    radius=np.sqrt(np.maximum(.046,(LEG-.023)**2-required**2))
    radial=length(flat(delta))
    excess=.019*np.logaddexp(.0,(radial-radius+.023)/.019)
    weighted=np.minimum(.174,smooth(excess,n*.037)+.16*excess)*b.caution
    fade=smooth(free,n*.018)*(1.-.98*smoother(f['lock'],.62,1.))
    f['ank']-=unit(delta*[1.,0.,1.])*(weighted*active*fade)[:,None]
    # Lift during the moving middle of the swing. Rise according to swing speed
    # and low clearance, not noise and not per-frame height clipping.
    h=f['lift'];move=length(flat(np.gradient(c,t,axis=0)))
    aim=b.swing_height*ease(move,1.056,3.182)*active*(1.-ease(h,.026,.162))
    amount=smooth(aim,n*.038)*raise_to
    f['ank']+=EY*amount[:,None]
    f['lift']+=amount

def project_support(a,r,b):
    q=a.request;c=a.cut;u=c.u;n=q.hz
    rp=ry(a.h+.392*a.y['hip_yaw'])@xyz(c.incline,.0,-.34*c.lateral+.33*a.y['hip_roll'])
    r[1]=blend(straight_hip(a),rp,c.active)
    feet=[foot_plan(a,s)for s in (-1,1)]
    for f in feet:
        support(a,f,b.brake)
        arc_support(a,f)
        relieve(a,f,b)
        settle_ankle(a,r[1],f,b)
        relieve_air(a,r[1],f,b)
    separate(a,feet,b)
    vertical(a,feet,r[1])
    suit(a,r,feet)
    solve_legs(a,feet,r)
    a.feet=feet

def rebound(params=None,debug=False,*,model=None,adjust=None):
    q=Redirect(**params)if isinstance(params,dict)else params or Redirect()
    b=adjust or Cushion()
    a=fit_pressure(q,learned()if model is None else model,b)
    r={0:np.broadcast_to(ID,(len(a.t),3,3))}
    project_support(a,r,b)
    x=finish(a,r)
    return (x,a)if debug else x
