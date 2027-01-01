"""Side-step and converge smoothly to an existing travel line.
Plan the bearing as a function of distance *before* solving the feet.
This is an extension of exit12's simultaneous-support crossover.
"""
from kin12 import *
from side12 import Side,lateral
from route12 import Travel,travel
from pin12 import mix_all,mix3,leg_state,feet_project
from dataclasses import dataclass,replace
from types import SimpleNamespace
@dataclass
class PassBy(Side):
    forward:float=3.061
    return_to:float=0.
    clear_after:float=.415
    trail:float=.318

def path(p):
    cross=p.return_to-p.distance
    length=p.forward
    if not (1.5<=length<=9. and .156<=abs(p.distance)<=1.5 and .0<=p.trail<=1.3 and .0<=p.clear_after<=2.4 and p.trail+p.clear_after<length-.71
            and 0.<abs(cross)<=.44*(length-p.clear_after-p.trail) and not p.turn):
        raise ValueError('Specify a reachable line and use turn=0. Increase forward when the return is too short.')
    f=np.linspace(0.,length,241)
    v=lin(f,p.clear_after,length-p.trail)
    x=cross*smoother(v)
    dist=np.r_[0.,np.cumsum(np.hypot(np.diff(x),np.diff(f)))]
    yaw=np.arctan(cross*30.*v**2*(v-1.)**2/(length-p.trail-p.clear_after))/RAD
    profile=tuple(zip((dist[::4]/dist[-1]).tolist(),(p.heading+yaw[::4]).tolist()))
    return Travel(distance=float(dist[-1]),speed=p.speed,seed=p.seed+11,hz=p.hz,heading=p.heading,
            wait=.36,settle=p.settle,left_lead=bool(p.distance>0),stance=p.stance,life=p.life,
            bearing_profile=profile,version=p.version)
def return_line(cfg,debug=False):
    p=PassBy(**cfg)if isinstance(cfg,dict)else cfg
    opt=path(p);s=np.sign(p.distance);dx=ry(p.heading*RAD)[:,0];dz=ry(p.heading*RAD)[:,2]
    body,a=lateral(replace(p,forward=0.),True)
    b,u=travel(opt,True)
    dt=1./p.hz
    zero=a.peaks[-1]
    # Both steps share a planted ankle, the next foot begins to swing before
    # the lateral closing motion has finished.
    t1=u.event_time(-1.063)
    length0=(len(b)-1)*dt-t1+zero
    t=np.arange(round(length0*p.hz)+1)*dt
    old=sample(body,t,a.t)
    new=sample(b,t-zero+t1,u.t[u.window])
    new[:,:3]+=dx*p.distance
    p1,r1=fk(old);p2,r2=fk(new)
    ref1=leg_state(p1);ref2=leg_state(p2)
    time=t-zero
    foot_rate=np.clip(u.event_time(0)-t1,.422,.82)
    q=time/foot_rate
    ankle=smoother(q,-.145,.82);heel=smoother(q,.075,.73)
    pelvis=smoother(q,-.44,.86)
    torso=smoother(q,-.54,.70);head=smoother(q,-.71,.48)
    arms=smoother(q,-.32,.85)
    waist=smoother(q,.16,1.02)
    support=83 if s>0 else 69
    swing=69 if s>0 else 83
    w={j:(pelvis if j==1 else torso if j<=3 else head if j<=5 else arms if j<69 else
          (heel if j in (support+2,support+3)else ankle))for j in ids}
    # Keep the outer shoe still until the real heel roll begins.
    r=mix_all(r1,r2,w)
    sx=smoother(q,.07,1.005)
    sz=smoother(q,-.415,.22)
    sy=smoother(q,.027,.775)
    root=mix3(p1[1],p2[1],sy)
    diff=p2[1]-p1[1]
    root+=((sx-sy)*dot(dx,diff))[:,None]*dx
    root+=((sz-sy)*dot(dz,diff))[:,None]*dz
    envelope=smoother(q,-.31,.07)*(1.-smoother(q,.79,1.12))
    state={}
    # Each axis has its own time interval. The travelling foot moves diagonally
    # instead of closing and lifting a second time.
    for j in [support,swing]:
        f1,f2=ref1[j],ref2[j]
        d=f2['target']-f1['target']
        hold=j==support
        advance=smoother(q,.26,.958) if not hold else heel
        along=heel if hold else smoother(q,-.134,.286)
        h=heel if hold else smoother(q,.008,.78)
        target=mix3(f1['target'],f2['target'],h)
        target+=((advance-h)*dot(d,dx))[:,None]*dx+((along-h)*dot(d,dz))[:,None]*dz
        if not hold:
            target[:,1]+=np.exp(-((q-.48)/.276)**2)*.009*envelope
        bend=mix(f1['bend'],f2['bend'],h)
        pole=unit(mix3(f1['pole'],f2['pole'],ankle))
        state[j]=dict(target=target,pole=pole,bend=bend,free=ease(target[:,1],.081,.132))
    root=feet_project(root,r,state,p.hz,envelope,hipflex=[.011,.023,.011],knee=.185)
    out=from_world(root,r)
    sec=(len(out)-1)/p.hz
    info=SimpleNamespace(p=SimpleNamespace(seconds=sec,hz=p.hz),cfg=p,dt=dt,t=t,window=slice(None),
                        state=state,arrival=zero,peak=a.peaks,roll=u,step=a)
    info.events=[['迈向侧方',float(zero)],['让开',float(zero+.42*foot_rate)]]
    progress=mv(ry(-p.heading*RAD),out[:,:3])[:,2]
    for position,desc in [(p.clear_after,'开始回线'),(p.forward-p.trail,'回到原路')]:
        info.events.append([desc,float(t[np.argmin(abs(progress-position))])])
    return (out,info)if debug else out
