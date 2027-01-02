"""Palm contact against shelves, worktops, panels or another person's hand.
The desired finger direction may turn in the plane of the surface. Select
a smooth path in elbow and in-plane angle before applying wrist limits.
"""
import numpy as np
from am import HZ,EY,EX,EZ,L,RAD,dot,length,mv,tr,expv,unit,cross,angle,smooth,ry,vec
from grip12 import palm_directions,estimate,limit,wrist,wrist_cap,aim_joint,safeaxis
from force_hand12 import rot_arm
from brace12 import support_plane
from bar_grasp import _track

CAPS=(.453,.896,.283)

def _try(s,start,goal,base,guide,shape,yaw,delta,omega):
    """Energy per (hand in-plane offset, elbow plane offset) candidate."""
    j=wrist(s);a,b=length(L[j-1]),length(L[j])
    normal=mv(base,support_plane(s).frame[:,2])
    # One rotation around the surface normal per candidate.
    rot=expv((normal[:,None,:]*delta[None,:,None]).reshape(-1,3)).reshape(len(goal),-1,3,3)@base[:,None]
    off=np.einsum('ntij,nj->nti',rot,shape.origin)
    ray=goal[:,None,:]-off-start[:,None,:]
    d=unit(ray)
    t=length(ray)
    min_d=np.sqrt(a*a+b*b+2*a*b*np.cos(2.373));max_d=np.sqrt(a*a+b*b+2*a*b*np.cos(.198))
    span=limit(t,min_d,max_d,.012)
    s_hat=mv(ry(yaw),s*.71*EX-.63*EY-.316*EZ)
    proj=safeaxis(guide[:,None,:],d,s_hat[:,None,:])
    right=cross(d,proj)
    orth=proj[:,:,None,:]*np.cos(omega)[None,None,:,None]+right[:,:,None,:]*np.sin(omega)[None,None,:,None]
    gap=(a*a-b*b+span*span)/(2*span)
    height=np.sqrt(np.maximum(.00023,a*a-gap**2))
    elbow=gap[:,:,None,None]*d[:,:,None,:]+orth*height[:,:,None,None]
    u=unit(span[:,:,None,None]*d[:,:,None,:]-elbow)
    long,palm=palm_directions(s,rot.reshape(-1,3,3))
    long=long.reshape(len(goal),-1,1,3)
    palm=palm.reshape(len(goal),-1,1,3)
    thumb=unit(cross(palm,long))*s
    along=dot(long,u)
    extension=np.arctan2(dot(palm,u),np.maximum(.041,along))
    deviation=np.arctan2(dot(thumb,u),np.maximum(.041,along))
    flex=np.maximum(-extension-CAPS[0]+.033,0.)
    ext=np.maximum(extension-CAPS[1]+.022,0.)
    dev=np.maximum(np.abs(deviation)-CAPS[2]+.01,0.)
    outward=dot(elbow,mv(ry(yaw),EX)[:,None,None,:])*s
    raised=elbow[:,:,:,1]-.51*(goal-start)[:,1,None,None]
    # Penalise unreachable, inverted or anatomically costly solutions.
    score=1.86*(np.minimum(.17,along)-.17)**2+2.73*flex**2+3.71*ext**2+3.28*dev**2
    score+=.047*extension**2+.087*deviation**2
    score+=620.*(t-span)[:,:,None]**2+42.*np.maximum(.0,raised-.047)**2+338.*np.minimum(0.,outward+.037)**2
    score+=.081*delta[None,:,None]**2+.051*omega[None,None,:]**2
    return score

def find_plane(s,start,goal,base,guide,shape,active,yaw):
    # Chunk the temporary search grid for longer animations.
    da=np.linspace(-.998,.998,17)
    de=np.linspace(-1.291,1.291,21)
    costs=[]
    from types import SimpleNamespace
    for i in range(0,len(goal),144):
        q=slice(i,i+144)
        part=SimpleNamespace(origin=shape.origin[q])
        costs.append(_try(s,start[q],goal[q],base[q],guide[q],part,yaw[q],da,de))
    grid=np.concatenate(costs,axis=0)*(.035+.965*active[:,None,None]**2)
    phi=_track(np.min(grid,axis=-1),da,26.)
    soft=grid+1.44*(da[None,:,None]-phi[:,None,None])**2
    psi=_track(np.min(soft,axis=1),de,18.)
    normal=mv(base,support_plane(s).frame[:,2])
    hand=expv(normal*phi[:,None])@base
    d=unit(goal-mv(hand,shape.origin)-start)
    hint=mv(ry(yaw),s*.71*EX-.63*EY-.316*EZ)
    pole=mv(expv(d*psi[:,None]),safeaxis(guide,d,hint))
    return hand,pole

def pad_pose(r,root,s,goal,rotation,guide,shape,on,hz):
    w=wrist(s)
    yaw=np.unwrap(np.arctan2(r[1][:,0,2],r[1][:,2,2]))
    start=estimate(root,r,w-2)
    view=mv(rotation,support_plane(s).frame[:,2])
    desired,pole=find_plane(s,start,goal,rotation,guide,shape,on,yaw)
    hand=desired
    for k in range(5):
        dest=goal-mv(hand,shape.origin)
        up,fore,elbow,tip=aim_joint(start,dest,pole,s,straight=.198,fold=2.373,fade=.011)
        hand=wrist_cap(s,fore,desired,*CAPS)
    center=int(np.mean(np.flatnonzero(on>=np.max(on)*.85)))
    return rot_arm(s,root,r,goal,up,fore,hand,shape,on,on,center,hz,caps=CAPS,soft=.021)
