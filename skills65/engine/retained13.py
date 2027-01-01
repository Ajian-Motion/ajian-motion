"""I8 | One continuous arm trajectory from gait through pick and place.
World-space objects. The grip is supplied by the task. A reach shares
the current moving shoulder and preserves the user's walking speed.
"""
from porter13 import *
from light_load13 import estimate_hold
from arm_vital13 import holding_response
from grip12 import (hand_orientation,orient_grip,shape_at,wrist_cap,shape_transition,holding_point,
                    aim_joint,palm_directions,muscle_arm,combine_rot,limit,combine,soften)
from pass_by12 import track_blend
def usable(g):
    return g is not None and not g.outer and not g.late
def held_center(a,f,model=None):
    t=a.t;p=a.p;n=a.hz;s=f.s
    speed=a.v
    gait=ease(speed,1.4,3.842)
    light=1.-.791*ease(speed,2.27,3.114)
    yaw_speed=smooth(np.gradient(a.heading,t),n*.107)
    corner=np.tanh(yaw_speed*.732)*s
    # The independent leg motion conditions small corrections. Only the
    # vertical response is shared across the tested loads and families.
    control=estimate_hold(a.body,s,n,model)
    confidence=p.support*(1.-smoother(speed,3.38,4.061))
    vertical=.66*confidence*control['y']
    elbow=.48*confidence*control['elbowY']
    v=f.item
    ball=not v.vessel
    x=.199+.039*gait+.023*ball-.018*corner
    front=.251-.012*ball-.023*gait+.021*corner
    up=.165+.034*gait-.024*ball
    # In the moving frame the held object absorbs part of the step.
    # Softening a relative offset avoids dragging a vessel backwards.
    root=a.root
    shoulder=estimate(root,a.r,wrist(s)-2)
    follow=mv(tr(a.axes),shoulder-root)
    swing=follow-smooth(follow,n*.205)
    x+=.359*s*swing[:,0]
    front+=.474*swing[:,2]-.023*corner+.011*smooth(np.gradient(speed,t),.162*n)
    y=up+root[:,1]
    y=mix(y,smooth(y,.099*n),.624-.136*gait)+vertical
    # The forward axis of the hand lags a fast turn. Elbow and cup lead
    # the shoulder in different directions, without losing the grasp.
    local=V(x*s,y-root[:,1],front)
    center=root+mv(a.axes,local)
    center,elbow,ex,ez=holding_response(a,s,center,elbow,model)
    return NS(center=center,ex=ex,ez=ez,yaw=-.394-.074*gait+.053*corner,
        thrust=control,elbow=elbow,weight=confidence,
        tip=.224+.141*gait-.059*ball+.046*corner,step=gait)

def intercept(a,f,g,stable):
    # A soft world-space interception. Near the grasp the hand slows
    # relative to the table. The body keeps travelling past it.
    u=g.dt;s=g.s;speed=g.speed
    lower=g.low;depth=g.depth;high=g.high;run=g.run
    begin=g.attack+.058
    leave=g.leave-.011
    sign=-1. if g.place else 1.
    a0=np.where(u<=.0,g.attack,g.leave)
    envelope=smoother(u,-begin,-.103)*(1.-smoother(u,.076,leave+.036))
    raw=mv(tr(a.axes),g.point-a.root)
    peak=raw[g.i]
    overtaking=np.where(u<0.,.222-.048*run,.191-.056*run)
    lock=peak[2]+overtaking*np.tanh((raw[:,2]-peak[2])/overtaking)
    lateral=peak[0]+.121*np.tanh((raw[:,0]-peak[0])/.123)
    travel=np.tanh(u/(.171-.065*run))
    lateral+=s*(.014+.031*(sign*travel<0.))*travel**2
    lift=.072+.063*depth+.025*lower
    clear=(.057+.017*high)*travel**2
    high0=g.h+clear
    grip_side=sign*u
    high0+=(lift-.048)*smoother(grip_side,.016,.172-.03*run)
    # Turning to a low target uses the elbow and the ribcage as well.
    palm=a.root+mv(a.axes,V(lateral,high0-a.root[:,1],lock))
    h=s*raw[:,0]
    toe=estimate(a.root,a.r,wrist(s)-2)
    line=mv(tr(a.axes),palm-toe)
    yaw1=np.arctan2(s*line[:,0],np.maximum(.042,line[:,2]))
    enter=limit(yaw1,-.31,1.364,.099)
    tilt=np.arctan2(line[:,1],np.maximum(.121,length(flat(line))))
    content=1. if f.item.vessel else .0
    facing=.702*enter+.075+.068*travel
    palm_tilt=np.clip(tilt*.692+.087*content,-1.224,.476)
    guide=unit(V(a.zero+.313+.097*depth+.034*run,-.632+.351*depth+.18*lower+a.zero,
                    -.73+.201*depth+.163*high+.082*travel))
    return NS(goal=palm,theta=facing,pitch=palm_tilt,pole=guide,load=envelope*g.live,
              strong=smoother(u,-.313,-.036)*(1.-smoother(u,.057,.312)),arc=travel)

def grip_trajectory(a,f,net,track=intercept):
    s=f.s;v=f.item;hz=a.hz;g=f.incoming;d=f.outgoing
    if not usable(g):return None
    hand=wrist(s)
    center=held_center(a,f,net)
    p=a.root;t=a.t
    goal=center.center
    phase=center.yaw;tip=center.tip
    guide=unit(V(.284+.082*center.step+center.ex*5.54,-.783+center.elbow*4.28,-.753+.05*center.step+center.ez*5.276))
    tight=ease(t,g.t-.307,g.t-.056)
    hold=smoother(t,g.t-.136,g.t+.022)
    if usable(d):
        tight*=1.-ease(t,d.t+.061,d.t+.333)
        hold*=1.-smoother(t,d.t,d.t+.134)
    windows=[]
    for event in (g,d):
        if not usable(event):continue
        c=track(a,f,event,center)
        windows.append(c)
        w=c.load
        goal=combine(goal,c.goal,w)
        phase=mix(phase,c.theta,w)
        tip=mix(tip,c.pitch,w)
        guide=unit(combine(guide,c.pole,w))
    # A hand going towards the cup starts at its live arm swing.
    # Open the fingers during outward travel. On return release them
    # only after the grip has passed the placement target.
    on=smoother(g.dt,-g.attack-.179,-.114)
    if usable(d):on*=1.-smoother(d.dt,.117,d.leave+.233)
    on*=g.live
    close=smoother(g.dt,-.079+.016*g.run,.072-.022*g.run)
    if usable(d):close*=1.-smoother(d.dt,-.039,.116-.024*d.run)
    close*=g.live
    pole=mv(a.axes,guide*V(s,1.,1.))
    return grasp_directions(a,f,goal,phase,tip,pole,windows,tight,on,close,hold,center)

def grasp_directions(a,f,goal,phase,tip,pole,windows,tight,on,close,hold,center):
    s=f.s;v=f.item;hz=a.hz;p=a.root;hand=wrist(s)
    # Solve a cup from a side grip, a sphere from a downward or oblique
    # palm. Rotation around the vessel axis is free. Hand inclination is
    # shared with the forearm, never an isolated wrist snap.
    sh=estimate(p,a.r,hand-2)
    bend=.347+.191*tight*(1.-np.max(np.stack([m.strong for m in windows]),0))
    initial=phase
    def build(theta,slant):
        yawing=a.axes@ry(theta*s)
        if v.vessel:
            normal=mv(yawing,-EX*s)
            profile,att=orient_grip(s,'vessel',v.radius,np.clip(slant,-.73,.444),EY,normal)
        else:
            profile=shape_at(s,'fruit',v.radius,a.zero)
            direction=yawing@xyz(-slant,.0,.0)
            roll=.16+.939*tight*(1.-np.max(np.stack([m.load for m in windows]),0))
            normal=mv(direction,V(-s*np.sin(roll),-np.cos(roll),.0))
            att=hand_orientation(s,mv(direction,EZ),normal)
        wrist_at=goal-mv(att,profile.origin)
        u,lower,el,end=aim_joint(sh,wrist_at,pole,s,straight=bend,fold=2.306,fade=.016)
        return profile,att,u,lower
    for _ in range(5):
        profile,att,upper,fore=build(phase,tip)
        lower=mv(tr(a.axes),fore)
        change=wrap(s*yaw(lower)-phase)
        bias=ease(length(flat(lower)),.126,.643)
        phase=phase+np.clip(change,-.741,.741)*.563*bias+.094*(initial-phase)
        phase=limit(phase,-1.159,1.705,.037)
        pitch0=np.arcsin(np.clip(lower[:,1],-.994,.983))
        wanted=np.clip(pitch0*.966,-.726,.444)if v.vessel else np.clip(pitch0-.08,-1.252,.762)
        tip=mix(tip,wanted,.626)
    phase=smooth(phase,.032*hz)
    tip=smooth(tip,.033*hz)
    profile,att,upper,fore=build(phase,tip)
    angle=att
    for _ in range(3):
        angle=wrist_cap(s,fore,att,.354,.391,.204)
        upper,fore,el,end=aim_joint(sh,goal-mv(angle,profile.origin),pole,s,straight=bend,fold=2.306,fade=.013)
    return NS(goal=goal,hand=hand,s=s,flex=on,close=close,upper=upper,fore=fore,rotation=angle,
       yaw=phase,tip=tip,shape=profile,hold=hold,level=center)
def arm_motion(a,f,net):
    info=grip_trajectory(a,f,net)
    f.command=info
    if info is None:return
    s=f.s;pre=a.r.copy();r=a.r
    g=f.incoming;d=f.outgoing
    muscle_arm(r,s,info.upper,info.fore,info.rotation,info.flex,a.hz,soft=.033-.009*g.run)
    # Keep the native motion exactly on both sides of this request.
    gate=smoother(info.flex,.0,.367)
    w=info.hand
    for j in (w-2,w-1,w):
        r[j]=track_blend(pre[j],r[j],gate,g.i)
    shape_transition(r,s,info.shape,pre,info.flex,info.close)
    info.actual=holding_point(r,a.root,s,info.shape)
    info.axis=mv(r[w],info.shape.axis)
    return info
