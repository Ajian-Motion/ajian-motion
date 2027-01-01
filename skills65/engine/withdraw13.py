"""I8 | A free arm needs no inverse solution against a table behind us.

Transport the plane at release in the walking frame. Fold the elbow
in that plane to produce a moving, retracting hand. Fade back to the
ongoing swing without requesting an unreachable backward grip.
"""
from intervene13 import *

def skim(a,f,g,center):
    c=intercept(a,f,g,center)
    rate=ease(g.speed,1.584,4.46)
    u=g.dt
    d=mv(tr(a.axes),c.goal-a.root)
    d[:,2]+=.535*rate*(d[g.i,2]-d[:,2])
    c.goal=a.root+mv(a.axes,d)
    # The greatest joint demand is often on the way out, far before
    # the catch. Open the reach gradually while withdrawing the swing.
    wave=smoother(u,-g.attack-.091,-.047)
    fade=1.-smoother(u,.074,g.leave+.041)
    c.load=mix(c.load,wave*fade*g.live,rate)
    return c

def prepare_swing(a,f,info):
    w=info.hand;h=a.hz
    level=0.*a.t
    for g in (f.incoming,f.outgoing):
        if not usable(g):continue
        e=g.dt
        power=.841*ease(g.speed,1.864,4.617)
        if not g.place:
            adjust=smoother(e,-g.attack-.423,-g.attack+.013)*(1.-smoother(e,-.183,.034))
        else:
            adjust=smoother(e,.091,.313)*(1.-smoother(e,g.leave+.014,g.leave+.59))
        level+=power*adjust*g.live
    if not np.any(level>.0001):return
    pre=a.r.copy();r=a.r
    for j in [w-2,w-1]:
        local=tr(a.axes)@r[j]
        shape=soften(local,.129*h)
        r[j]=a.axes@blend(local,shape,np.clip(level,.0,.987))
    for j in range(w,w+16):r[j]=r[par[j]]@(tr(pre[par[j]])@pre[j])

def after_touch(a,f,info,inertia=False):
    d=f.outgoing
    if not usable(d):return
    i=d.i;s=f.s;h=a.hz
    u=d.dt;v=f.item.vessel
    forward=a.axes
    start=tr(forward[i])
    high=d.high
    run=ease(d.speed,1.06,4.616)
    duration=.246-.05*run
    # The initial plane is measured before deforming the return. The
    # elbow keeps the same side of this plane even when it folds.
    j=info.hand-2
    A=length(L[j+1]);B=length(L[j+2])
    upper=mv(start,info.upper[i])
    fore=mv(start,info.fore[i])
    span=upper*A+fore*B
    now=estimate(a.root,a.r,j)
    line=mv(tr(forward),d.point-now)
    offset=mv(start,mv(info.rotation[i],info.shape.origin[i]))
    desired=line-offset
    desired+=span-desired[i]
    forward_travel=span[2]-desired[:,2]
    lateral=s*(span[0]-desired[:,0])
    active=smoother(u,-.018,duration*.826)
    extended=smoother(u,.066,duration*1.327)
    # In a fast pass allow a short visual hand-off. The hand follows
    # only the first part of the world displacement.
    reach=np.clip((.118+span[2])*.897,.146,.243)
    follow=(1.-.28*run)*forward_travel
    drift=np.clip((span[0]*s-.093)*.817,.062,.201)
    lengthwise=reach*np.tanh((follow+(.095 if v else .025)*active)/reach)
    if v:
        # Clear the finger pads in the available space before rotating
        # the elbow back into the travelling swing.
        draw=smoother(u,-.019,.075)*(1.-smoother(u,.077,.193))
        lengthwise+=.037*draw*(1.-.816*run)
    lengthwise-=.056*extended
    x=span[0]-s*(drift*active+.059*np.tanh(lateral/.059))
    z=span[2]-lengthwise
    y=span[1]+.045*np.tanh((desired[:,1]-span[1])/.045)
    y+=(.054 if v else .094)*(1.-.69*high)*active-.054*extended
    point=V(x,y,z)
    # Rotation-minimising transport of the elbow pole. In contrast to
    # recomputing it from a fixed world direction, this remains defined
    # as the wrist crosses the line that used to guide the elbow.
    direction=unit(point)
    old=unit(span)
    carry=align(old,direction)
    plane=unit(upper-dot(upper,old)*old)
    plane=mv(carry,plane)
    dmin=np.sqrt(A*A+B*B+2.*A*B*np.cos(2.123))
    dmax=np.sqrt(A*A+B*B+2.*A*B*np.cos(.238))
    r=np.clip(length(point),dmin,dmax)
    if inertia:
        # Closing through a nearly straight elbow amplifies a tiny
        # distance change. Guide the joint angle during the first
        # fraction of a second while leaving the angle at touch intact.
        near=ease(length(span),.326,.416)
        turn=np.arccos(np.clip((r*r-A*A-B*B)/(2.*A*B),-1.,1.))
        old=angle(upper,fore)
        rate=.274+.726*smoother(u,-.028,.142-.017*run)
        gate=mix(rate,1.,.277*(1.-near))
        wish=old+(turn-old)*gate
        r=np.sqrt(A*A+B*B+2.*A*B*np.cos(wish))
    radius=(A*A-B*B+r*r)/(2.*r)
    height=np.sqrt(np.maximum(.0001,A*A-radius**2))
    nextU=unit(direction*radius[:,None]+plane*height[:,None])
    nextF=unit(direction*r[:,None]-nextU*A)
    # Avoid rolling the palm independently of the forearm. A mild
    # uncurl lets it return to the orientation of the free swing.
    hand_rel=start@info.rotation[i]
    turned=align(fore,nextF)@hand_rel
    release=smoother(u,-.022,.043)
    info.upper=unit(combine(info.upper,mv(forward,nextU),release))
    info.fore=unit(combine(info.fore,mv(forward,nextF),release))
    info.rotation=blend(info.rotation,forward@turned,release)
    info.close*=1.-smoother(u,-.071,.079-.017*run)
    late=1.-smoother(u,.121-.039*run,.617-.133*run)
    keep=u<.0
    info.flex=np.where(keep,info.flex,info.flex[i]*late)

def lift_away(a,f,net):
    info=grip_trajectory(a,f,net,track=skim)
    f.command=info
    if info is None:return
    after_touch(a,f,info)
    prepare_swing(a,f,info)
    return apply_arm(a,f,info,.053*ease(max(f.incoming.speed,f.outgoing.speed if usable(f.outgoing)else .0),2.56,4.316))
lift_away.prepare=forecast

def glide(q,debug=False,*,models=None):
    return show_delivery(q,debug,models=models,driver=lift_away)
