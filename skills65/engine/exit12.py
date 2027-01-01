"""Overlap a lateral step with a forward step using a shared support.
The crossover has one swing phase for the inside foot. Separate headings,
support anchors and root travel prevent a pause to change gait.
"""
from kin12 import *
from pin12 import *
from route12 import Travel,travel
from types import SimpleNamespace

def sideways_forward(p,body,a):
    s=np.sign(p.distance)
    assert p.forward>=.3
    H=ry(p.heading*RAD)
    dz=H[:,2];dx=H[:,0]
    z=0.24*.5/max(.6,p.forward)
    # A small approach turn continues through the first steps.
    opt=Travel(distance=p.forward,speed=p.speed,seed=p.seed+11,hz=p.hz,heading=p.heading,
           wait=.36,settle=p.settle,left_lead=bool(s>0),stance=p.stance,life=p.life,
           bearing_profile=()if not p.turn else [(0,p.heading),(min(.8,1.48/p.forward),p.heading+p.turn)],
           version=p.version)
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
    return out,info
