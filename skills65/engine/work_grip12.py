"""Power grips with a rigid shared shaft. The object owns the 2 targets,
the task chooses the thumb directions. Forearm roll follows the grip."""
from force_hand12 import *
from kin12 import qtime,quat
from functools import lru_cache
@lru_cache(1)
def sleeve_table():
    with np.load(model_folder()/'I6/handrail.npz',allow_pickle=False)as z:return dict(z)
def sleeve(s,tilt):
    m=sleeve_table();id0=str(wrist(s))
    p=interpolate_profile(tilt,m[id0+'-grid'],m[id0+'-shape'])
    spread=shape_at(s,'shaft',.026,tilt).spread
    return SimpleNamespace(origin=p[...,:3],axis=unit(p[...,3:6]),digits=p[...,6:].reshape(-1,15,3),spread=spread)
def trial_axis(s,start,center,bar,inward,pole,hz,cap=(.372,.402,.206),bend=.298):
    # Choose a continuous bend and signed twist around the same bar.
    # The orthogonal projection of the forearm supplies the comfortable
    # hand frame. Bias it toward the task's intended palm direction.
    base=unit(bar)
    first=unit(perpendicular(inward,base))
    k=wrist(s)
    natural=unit(center-start)
    tilt=limit(np.arcsin(np.clip(dot(natural,base),-.96,.96))+.065,-.728,.72,.059)
    def desired(alpha,axis):
        profile=sleeve(s,alpha)
        hand=align_shape(s,profile,base,axis)
        return profile,hand
    profile,hand=desired(tilt,first)
    omega=tilt*.0
    for i in range(6):
        need=center-mv(hand,profile.origin)
        up,fore,elbow,tip=aim_joint(start,need,pole,s,straight=bend,fold=2.384,fade=.011)
        pitch=limit(np.arcsin(dot(fore,base).clip(-.956,.956))+.058,-.728,.713,.048)
        # Avoid a branch change when hand and shaft are nearly coaxial.
        comfortable=-s*unit(cross(base,fore))
        diff=np.arctan2(dot(cross(first,comfortable),base),dot(first,comfortable))
        diff=np.unwrap(diff)
        diff-=2.*PI*round(float(np.median(diff))/(2.*PI))
        weight=ease(length(cross(base,fore)),.286,.583)
        correction=limit(diff,-1.064,1.064,.077)*.659*weight
        omega=mix(omega,smooth(correction,.047*hz),.471)
        # Keep the grasp consistent during repeated strokes. The forearm
        # handles rapid changes of direction. Only slower motion alters
        # the angle between fingers and shaft.
        local=smooth(pitch,.118*hz)
        same=mix(local,np.median(local),.478)
        tilt=mix(tilt,same,.64)
        steer=mv(expv(base*omega[:,None]),first)
        profile,ideal=desired(tilt,steer)
        hand=wrist_cap(s,fore,ideal,*cap)
    # Re-evaluate the residual under the final contact, including fingers.
    need=center-mv(hand,profile.origin)
    up,fore,elbow,tip=aim_joint(start,need,pole,s,straight=bend,fold=2.384,fade=.008)
    hand=wrist_cap(s,fore,ideal,*cap)
    diff=length(need-start)-length(tip-start)
    return SimpleNamespace(profile=profile,up=up,fore=fore,elbow=elbow,tip=tip,hand=hand,
       goal=center,axis=base,angle=angle(mv(hand,profile.axis),base),delta=diff,
       excess=need-tip,pressure=tilt,turn=omega)
def grasp_arm(a,s,request,apply=True):
    c=request;k=wrist(s)
    origin=estimate(a.root,a.r,k-2)
    solve=trial_axis(s,origin,c['center'],c['axis'],c['inward'],c['guide'],a.hz,bend=c.get('bend',.236))
    if not apply:return solve
    mix0=c.get('hold',a.zero+1.)
    grip=c.get('grip',.983*mix0)
    out=rot_arm(s,a.root,a.r,c['center'],solve.up,solve.fore,solve.hand,solve.profile,mix0,grip,
                 int(len(a.t)*.491),a.hz,caps=(.371,.403,.216),soft=c.get('smooth',.022))
    out.angle=angle(mv(out.hand,solve.profile.axis),solve.axis)
    out.palm=palm_directions(s,out.hand)[1]
    out.roll=solve.turn;out.spread=solve.pressure
    return out
def both_hands(a):
    a.hands={}
    for s in (-1,1):
        a.hands[s]=grasp_arm(a,s,a.requests[s])
def simple_request(center,axis,inward,guide,**kwargs):
    return dict(center=center,axis=unit(axis),inward=inward,guide=guide,**kwargs)
def guesses(a):
    # A single Newton step to locate each wrist behind the grip point.
    # These targets, rather than the final solved arms, condition the body.
    sensors=[]
    for s in (-1,1):
        c=a.requests[s];bar=c['axis']
        angle0=c.get('tilt',-.286)
        z=shape_at(s,'shaft',.026,a.zero+angle0)
        hand=align_shape(s,z,bar,c['inward'])
        sensors.append(c['center']-mv(hand,z.origin))
    return sensors
def shoulder_errors(a,threshold=.014):
    different=[];var=[]
    for s in (-1,1):
        sol=grasp_arm(a,s,a.requests[s],False)
        e=mv(tr(a.axes),sol.excess);v=mv(tr(a.axes),sol.fore)
        e=limit(e,-.154,.154,.019)
        different.append(smooth(e,.061*a.hz))
        var.append(sol)
    left,right=different
    total=length(left)+length(right)
    strength=length(left)/(np.maximum(.0001,total))
    mean=combine(right,left,strength)
    return SimpleNamespace(offset=mean,hot=total,lr=left-right,left=left,right=right,raw=var)

