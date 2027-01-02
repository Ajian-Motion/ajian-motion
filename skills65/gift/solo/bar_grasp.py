"""Continuous power grip for a round bar.

The long direction is from the little finger toward the thumb. A bent elbow
has one unconstrained angle around the shoulder-to-grip line. Choose that
angle jointly across the active frames, then fit finger abduction and palm
rotation. This matters when the shaft passes near an extended forearm.
"""
import numpy as np
from am import L,EX,EY,EZ,ID,HZ,PI,RAD,V,dot,length,cross,unit,mv,tr,ry,smooth,expv,mix,ease
from reach12 import aim_joint,safeaxis,limit,wrist_cap,wrist
from grip12 import shape_at,align_shape
from work_grip12 import sleeve
from types import SimpleNamespace

def _track(cost,grid,rate=164.):
    # Grid state is an angle in radians. A smooth path may deviate from
    # the local minimum to prepare a power stroke. No per-frame switching.
    prev=cost[0].copy()
    paths=np.zeros(cost.shape,dtype=np.int16)
    penalty=(grid[:,None]-grid[None,:])**2*rate
    j=np.arange(len(grid))
    for i in range(1,len(cost)):
        choices=prev[:,None]+penalty
        pred=np.argmin(choices,axis=0)
        paths[i]=pred
        prev=choices[pred,j]+cost[i]
    best=np.zeros(len(cost),dtype=np.int16)
    best[-1]=np.argmin(prev)
    for i in range(len(cost)-2,-1,-1):best[i]=paths[i+1,best[i+1]]
    return smooth(grid[best],.076*HZ)

def _bend_plane(s,start,point,bar,inward,guide,w,yaw):
    j=wrist(s);a=length(L[j-1]);b=length(L[j])+.053
    line=unit(point-start)
    base=safeaxis(guide,line,mv(ry(yaw),s*.87*EX-.32*EY-.17*EZ))
    base=safeaxis(base,line,EX*s-.06*EY)
    grid=np.linspace(-1.396,1.396,39)
    twist=cross(line,base)
    poles=base[:,None,:]*np.cos(grid)[None,:,None]+twist[:,None,:]*np.sin(grid)[None,:,None]
    lo=np.sqrt(a*a+b*b+2*a*b*np.cos(2.294));hi=np.sqrt(a*a+b*b+2*a*b*np.cos(.23))
    reach=limit(length(point-start),lo,hi,.01)
    d=(a*a-b*b+reach*reach)/(2*reach)
    u=line[:,None,:]*d[:,None,None]+poles*np.sqrt(np.maximum(1.e-6,a*a-d*d))[:,None,None]
    fore=unit(reach[:,None,None]*line[:,None,:]-u)
    tilt=np.arcsin(np.clip(dot(fore,bar[:,None,:]),-.9999,.9999))
    normal=unit(s*cross(fore,bar[:,None,:]))
    palm=dot(normal,inward[:,None,:])
    # The back of the elbow cannot fold through the torso. Upper arm
    # elevation is allowed for overhead work but penalised for low reaches.
    side=s*dot(u,mv(ry(yaw),EX)[:,None,:])
    height=u[:,:,1]-.46*(point-start)[:,1:2]
    elbow=365.*np.minimum(side+.041,0.)**2+84.*np.maximum(height-.028,0.)**2
    loss=.22*tilt**2+6.75*np.maximum(np.abs(tilt)-.649,0.)**2+.107*(1-palm)**2+elbow
    cost=loss*(.062+.938*w[:,None]**2)+.159*grid[None,:]**2
    chosen=_track(cost,grid)
    return unit(base*np.cos(chosen)[:,None]+twist*np.sin(chosen)[:,None]),chosen

def _continuous_normal(s,bar,inward,fore,on):
    v=s*cross(fore,bar)
    reliable=(length(v)>.27)&(on>.06)
    if reliable.any():
        x=np.arange(len(v))
        v=np.column_stack([np.interp(x,x[reliable],u[reliable])for u in v.T])
    v=smooth(v,.034*HZ)
    # Keep roll on one branch near a coaxial swing.
    v=unit(v-bar*dot(v,bar)[:,None])
    delta=np.arctan2(dot(cross(inward,v),bar),dot(inward,v))
    roll=np.unwrap(delta)
    idx=on>.04
    if idx.any():roll-=2*PI*round(np.median(roll[idx])/(2*PI))
    roll=limit(roll,-1.962,1.962,.12)
    roll*=.86
    return mv(expv(bar*smooth(roll,1.69)[:,None]),inward)

def power(s,start,goal,bar,inward,guide,on,yaw,kind='shaft',radius=.034):
    pole,choice=_bend_plane(s,start,goal,bar,inward,guide,on,yaw)
    w=wrist(s)
    # First pass uses the grip rather than the wrist as an elbow target.
    before=goal
    normal=inward
    for i in range(5):
        up,fore,elbow,_=aim_joint(start,before,pole,s,straight=.224,fold=2.367,fade=.011)
        norm=_continuous_normal(s,bar,inward,fore,on)
        raw=np.arcsin(dot(fore,bar).clip(-.991,.991))
        pitch=limit(smooth(raw,1.637),-.776,.776,.038) if kind=='shaft' else limit(smooth(raw,1.637),-.747,.464,.038)
        if i==0:tilt=pitch;normal=norm
        else:
            tilt=mix(tilt,pitch,.67)
            normal=unit(mix(normal,norm,.61))
        # The dense sleeve profile keeps the little finger continuous
        # at oblique grips. Preserve the measured cup radius for vessels.
        profile=sleeve(s,tilt) if kind=='shaft' else shape_at(s,kind,radius,tilt)
        ideal=align_shape(s,profile,bar,normal)
        hand=wrist_cap(s,fore,ideal,.382,.427,.206)
        before=goal-mv(hand,profile.origin)
    if kind=='shaft':profile.digits=smooth(profile.digits,1.53)
    return SimpleNamespace(tilt=tilt,pole=pole,normal=normal,profile=profile,ideal=ideal,choice=choice)
