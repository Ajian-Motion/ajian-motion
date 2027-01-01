"""Support selection for an existing stationary pickup or set-down.
No interaction type or animation IDs. Units are metres, radians and seconds.
"""
from types import SimpleNamespace
from kin12 import *
from action12 import combine_rot
def support_slot(foot,other,target,s,forward,radius,load):
    # Stance at the interaction in the walking basis. Respect the toe envelope.
    R=ry(forward);C=.5*(foot+other);goal=R.T@(target-C)
    delta=R.T@(foot-C)
    signed=lambda x:x*s
    lateral=signed(goal[0])
    shift=np.clip(.023+.049*load+.42*(lateral-.34),.0,.093)
    gap=radius+.052
    x=min(lateral-gap,signed(delta[0])+shift)
    z=goal[2]-(.114-.025*load)
    z=np.clip(z,max(delta[2]-.035,.011),delta[2]+.198)
    x=np.clip(x,signed(delta[0])-.018,signed(delta[0])+.088)
    step=R@V(s*x-delta[0],0.,z-delta[2])
    move=length(step)
    if move<.026:step=step*0
    return SimpleNamespace(step=step,angle=s*np.clip(np.arctan2(lateral,max(.055,goal[2]))*.188,.094,.231),centre=C,goal=goal,
        spread=length(flat(foot+step-other)),distance=length(flat(target-foot-step)))
def support_steps(a,hand,events,targets,radius,load):
    # Move the near foot while the outside foot is still on the floor.
    # On arrival use the last available swing; no slide across a planted phase.
    t=a.t;hz=a.hz;s=hand
    inside=a.feet[int(s>0)];other=a.feet[int(s<0)]
    anchor=inside['ank'];lift=anchor[:,1]-.077
    mid=np.where(lift>.013)[0]
    if not len(mid):raise ValueError('station needs a stride')
    first,last=mid[0],mid[-1]
    beg=min(t[first]+.085,t[first]+.4*(t[last]-t[first]))
    tail=t[last]-.107
    approach=events[0]
    dt=approach
    stepStart=max(.045,dt-.977);stepEnd=stepStart+.345+.041*load
    select=[]
    for idx,at in enumerate((0,-1)):
        slot=support_slot(anchor[at],other['ank'][at],targets[idx],s,a.h[at],radius,load)
        select.append(slot)
        if idx==0:
            if not np.any(slot.step):continue
            land=smoother(t,stepStart,stepEnd)
            w=land*smoother(t,beg+.138,beg-.098)
            landing=4*land*(1.-land)*np.clip(length(slot.step)/.082,0.,1.)
            anchor[:,1]+=(.033+.010*load)*landing
            inside['p']+=.067*landing
        else:w=smoother(t,tail-.149,tail+.101)
        anchor+=slot.step*w[:,None]
        inside['yaw']+=w*(slot.angle-(inside['yaw'][at]-a.h[at]))
        inside['pole']+=w*(slot.angle-inside['pole'][at])
    a.support=select
    return select
def bias(a,s,load):
    # Load the existing support before swinging. Move the pelvis over
    # the new foothold as the other leg leaves to start walking.
    t=a.t
    g=smoother(t,.008,.345)*smoother(t,.964,.594)
    g*=float(np.any(a.support[0].step))
    outward=.094 if s>0 else .099
    adjust=-s*outward*g
    start=a.clock.ramps[0].t0
    m=smoother(t,start-.372,start+.202)*smoother(t,start+.818,start+.239)
    adjust+=s*(.051+.01*load)*m
    a.root+=mv(a.R,V(adjust,-.013*g-.009*m,.012*m))
    return g,m
def hinge(a,hand,events,targets,load,radius):
    # Follow target bearing through the hips first, allow the ribcage
    # to finish the reach. Keep the free shoulder mobile and the spine coupled.
    s=hand;t=a.t;hz=a.hz;e=load
    slots=support_steps(a,s,events,targets,radius,e)
    g,m=bias(a,s,e)
    a.hinge=np.zeros_like(t)
    for i,(event,pos,slot)in enumerate(zip(events,targets,slots)):
        u=(t-event)*(1 if i==0 else -1)
        facing=a.h[0 if i==0 else -1]
        F=ry(facing)
        orient=np.arctan2(abs(slot.goal[0]),max(.071,slot.goal[2]))
        yaw=np.clip(.493*orient,.48,.785)
        ht=pos[1]
        reach=np.clip((.413-ht)*1.4,-.115,.115)
        pelvisY=.86-.078*e-.30*(.413-ht)
        roll=(.363+.038*e)
        peak=smoother(u,-.923,-.028)*smoother(u,.817+.085*e,.023)
        bend=smoother(u,-.795,-.021)*smoother(u,.832+.118*e,.045)
        aim=smoother(u,-.979,-.093)*smoother(u,.922+.063*e,.042)
        keep=smoother(u,-1.145,-.832)*smoother(u,1.12,.734)
        # Hip hinge with a small amount of lateral displacement. Let the
        # pelvis move backwards so the torso and payload have room.
        lateral=.001+.014*e
        back=-.014-.004*e+.43*(slot.goal[2]-.176)
        root=slot.centre+F@V(s*lateral,0.,back)
        origin=a.base[1]
        b0=origin[0 if i==0 else -1].copy()
        b0[1]=.903
        rest=b0+mv(a.R,V(s*(-.092*g+(.051+.01*e)*m),-.013*g-.009*m,.012*m))
        final=origin+mv(a.R,V(s*(.051+.01*e)*m,-.009*m-.007*e,.012*m))
        rest=mix(rest,final,smoother(u,.327,.899)[:,None])
        root[1]=pelvisY
        path=mix(rest,root,peak[:,None])
        # Ascent through planted foot; keep the horizontal component flowing.
        path+=mv(a.R,V(s*.018*peak*np.sin(4.*u),-.005*peak*(1-peak),.01*peak*np.sin(3.2*u)))
        a.root=mix(a.root,path,keep[:,None])
        # Roll before pitch, so lateral pelvic height is independent of hinge depth.
        phi=(1.315-.232*e+reach)*peak
        def body(pitch,lat,turn):
            return ry(facing+s*turn)@xyz(0.,0.,-s*lat)@xyz(pitch)
        poses={1:body(phi,roll*peak,yaw*aim),
               2:body((1.477-.22*e+reach)*bend,.275*peak,(yaw+.074)*aim),
               3:body((1.501-.205*e+reach)*bend,.262*peak,(yaw+.13)*aim),
               4:body((.99-.16*e)*bend,.155*peak,(yaw+.178)*aim),
               5:body((.791-.138*e)*bend,.117*peak,(yaw+.195)*aim)}
        for j,T0 in poses.items():a.r[j]=combine_rot(a.r[j],T0,keep)
        # Collarbones follow the thorax. Do not force the head to align with the back.
        for j in (6,32):
            a.r[j]=combine_rot(a.r[j],body((1.395-.202*e+reach)*bend,(.24+.027*((s>0)==(j==32)))*peak,(yaw+.138)*aim),keep)
        # Keep the free arm clear of the support knee as the chest folds.
        w=7 if s>0 else 33
        pend=body(.14*bend,.012*peak,.4*yaw*aim)
        for j,angle0 in [(w,.19),(w+1,.11),(w+2,.08)]:
            T0=pend@xyz((.265 if j==w else -.143)*bend,0.,-s*(angle0+.146)*bend)
            a.r[j]=combine_rot(a.r[j],T0,bend)
        inside=a.feet[int(s>0)];opposite=a.feet[int(s<0)]
        inside['pole']+=s*.241*peak
        opposite['pole']+=s*.018*peak
        a.hinge+=bend
    return slots

def segment_mass(p):
    # Normalized segment fractions. Shape approximation, not a force reading.
    com=.497*.25*(p[69]+p[83]+p[7]+p[33])+.081*p[5]
    for arm,leg in ((7,69),(33,83)):
        for a,b,w,v in ((arm,arm+1,.028,.436),(arm+1,arm+2,.016,.430),(arm+2,arm+6,.006,.506),
                        (leg,leg+1,.10,.433),(leg+1,leg+2,.0465,.433),(leg+2,leg+3,.0145,.5)):
            com+=w*((1-v)*p[a]+v*p[b])
    return com
def settle(a,hand,events,handle,mass_ratio):
    # A single bounded warm-start pass on the predicted body. During gait
    # there is no static constraint on the projected COM.
    p,_=fk(from_world(a.root,a.r))
    body=segment_mass(p)
    t=a.t;s=hand
    u=t-events[0];v=events[1]-t
    active=smoother(u,-.04,.167)*smoother(v,-.015,.164)
    ratio=mass_ratio*active[:,None]
    mixpos=(body+ratio*handle)/(1.+ratio)
    local=lambda x:mv(tr(a.R),x)
    near=a.feet[int(s>0)]['ank'];far=a.feet[int(s<0)]['ank']
    mid=(near+far)*.5
    d=local(mixpos-mid)
    span=local(near-far)
    error=np.zeros_like(d)
    # Pre-step: unload the moving foot before reaching for a grounded object.
    g=smoother(t,.07,.355)*smoother(t,.762,.496)*float(np.any(a.support[0].step))
    error[:,0]+=np.clip(.5*(-span[:,0])+.002*s-d[:,0],-.039,.039)*g
    # When both feet are set, leave room beyond the payload-side projection.
    share=np.clip(s*d[:,0]/np.maximum(.12,s*span[:,0])+.5,0.,1.)
    edge=(.5*s*span[:,0]-.029)
    desiredZ=(share-.5)*span[:,2]+.068
    wx=smoother(u,-.432,-.131)*smoother(u,.645,.300)
    wx+=smoother(v,-.423,-.123)*smoother(v,.65,.348)
    error[:,0]-=s*wx*np.clip(s*d[:,0]-edge,-.006,.036)
    error[:,2]+=wx*np.clip(desiredZ-d[:,2],-.019,.019)*.72
    # Transition to the first free step while the loaded side stays planted.
    carry=smoother(t,a.clock.ramps[0].t0-.079,a.clock.ramps[0].t0+.229)*smoother(t,a.clock.ramps[0].t0+.762,a.clock.ramps[0].t0+.389)
    error[:,0]+=carry*np.clip(.5*span[:,0]-d[:,0],-.027,.027)
    error=smooth(error,.083*a.hz)
    a.root+=mv(a.R,error)
    a.balance_offset=error
    return error
