"""Aquatic body solver for Ajian/AC02. It accepts direction fields, never
a recorded pose. Body tracks use 60 Hz, XYZW and the project's neutral bind.
"""
from __future__ import annotations
from pathlib import Path
import numpy as np
from dataclasses import dataclass
from scipy.linalg import solveh_banded
HERE=Path(__file__).resolve().parent
from kin12 import (RAD,EX,EY,EZ,ID,T,L,B,par,ids,tr,length,dot,cross,unit,frame,align,angle,
                   mv,mix,smooth,basis,ry,expv,xyz,blend,ease,rotvec,from_world,fixq,fk)
HZ=60.
SEA=1.645
def vec(a,n):
    return np.broadcast_to(a,(n,3))
def series(a,n):
    a=np.asarray(a,float)
    return np.broadcast_to(a,(n,))
def projected(v,n):return unit(v-dot(v,n)[...,None]*n)
def unit_tilt(x,y):
    z=unit(cross(x,y))
    return np.stack((cross(y,z),y,z),-1)
def pitch(x,z):
    y=unit(cross(z,x))
    return np.stack((x,y,cross(x,y)),-1)
def bias_toward(source,goal,alpha):
    return unit(source+np.asarray(alpha)[...,None]*(goal-source))
def limit_mag(x,r):
    return x*np.minimum(1.,r/np.maximum(1.e-8,length(x)))[...,None]
def transport(primary,hint,weight,blur):
    """Fit axial twist on the moving limb instead of averaging Euler angles.
    A straight arm lacks a reliable bend plane. Downweight that observation
    and transport the plane through the straight interval without a flip.
    """
    seed=int(np.argmax(weight))
    if weight[seed]<1e-4:seed=0
    base=np.empty_like(primary)
    base[seed]=projected(hint[seed],primary[seed])
    if length(base[seed])<.8:base[seed]=unit(cross(primary[seed],ID[np.argmin(abs(primary[seed]))]))
    rot=align(primary[:-1],primary[1:])
    for j in range(seed+1,len(base)):base[j]=rot[j-1]@base[j-1]
    for j in range(seed-1,-1,-1):base[j]=rot[j].T@base[j+1]
    b=cross(primary,base)
    theta=np.arctan2(dot(hint,b),dot(hint,base))
    known=weight>.091
    if np.any(known):
        theta=np.interp(np.arange(len(theta)),np.flatnonzero(known),np.unwrap(theta[known]))
    else:theta=np.unwrap(theta)
    # A weighted variational solve avoids twisting as a joint straightens.
    # Data confidence goes to zero at extension. The two regularisers bound
    # twist speed and change in speed without shrinking the actual arm reach.
    n=len(theta)
    w=.003+weight
    lam=blur**2*.44;mu=blur**4*.62
    abc=np.zeros((3,n));abc[0]=w
    abc[0,1:]+=lam;abc[0,:-1]+=lam;abc[1,:-1]-=lam
    abc[0,:-2]+=mu;abc[0,1:-1]+=4.*mu;abc[0,2:]+=mu
    abc[1,:-2]-=2.*mu;abc[1,1:-1]-=2.*mu;abc[2,:-2]+=mu
    theta=solveh_banded(abc,w*theta,lower=True,check_finite=False)
    return np.cos(theta)[:,None]*base+np.sin(theta)[:,None]*b
def hinge_plane(u,v,anchor,leg):
    cr=cross(u,v);strength=length(cr)
    if leg:
        # For a flutter kick the knee approaches extension on every cycle.
        # The pelvis keeps the leg plane well defined in these frames.
        h=projected(anchor,u)
        beta=.29+.64*(1.-ease(strength,.16,.65))
        forced=unit(cr+h*beta[:,None])
        forced=np.where((dot(forced,h)<-.2)[:,None],h,forced)
        return transport(u,forced,.50+.50*strength,2.59)
    h=unit(cr)
    return transport(u,h,ease(strength,.072,.61),2.75)
def palm_axes(s,w):
    long=unit(np.mean(L[[w+1,w+4,w+7,w+10]],axis=0))
    across=L[w+1]-L[w+10]
    thumb=projected(L[w+13],long)
    if dot(thumb,across)<0:across=-across
    radial=unit(.082*thumb+projected(across,long))
    return long,s*unit(cross(long,radial))
def swim_fingers(r,w,s,curl):
    direction,normal=palm_axes(s,w)
    for k,j in enumerate([w+1,w+4,w+7,w+10]):
        axis=unit(cross(L[j+1],normal))
        for m,shape in enumerate([.38,.73,.42]):
            q=expv(axis*(curl*shape*(.7+.17*k)+.016)[:,None])
            if m==0:q=q@expv(normal*((1.5-k)*s*.028*(1-curl))[:,None])
            r[j+m]=r[par[j+m]]@q
    for m in range(3):
        j=w+13+m
        a=.083+(.20 if m==0 else .29)*curl
        r[j]=r[par[j]]@xyz(-a*.53,s*a*.7,-s*a*.49)
def palm(pose,j,s,plane,r,k):
    u,v,h=[pose[:,j+t]for t in (0,1,2)]
    norm=projected(s*plane,v)
    # Pronation toward the thrust direction; treat the wrist vector as a soft
    # hint. Finger and thumb flexions are not present in the training records.
    pull=unit(smooth(-EY-.76*EZ+v*0.,2.))
    norm=projected(norm+.43*pull,v)
    palm_long,palm_z=palm_axes(s,k+2)
    # Share forearm roll between radius/ulna and hand. Forearm flex follows
    # the elbow hinge, hand follows the palm sweep with bounded deviation.
    bend=unit(cross(L[k+2],EZ))
    fore=basis(L[k+2],bend,v,projected(plane,v))
    sign=s
    fore_palm=projected(mv(fore,palm_z),v)
    theta=np.arctan2(dot(cross(fore_palm,norm),v),dot(fore_palm,norm))
    roll=smooth(np.clip(theta,-1.18,1.18),2.3)
    r[k+1]=expv(v*(.63*roll)[:,None])@fore
    norm=mv(expv(v*roll[:,None]),fore_palm)
    side=cross(norm,v)
    tang=np.maximum(.36,dot(h,v))
    alpha=.54*np.tanh(np.arctan2(dot(h,norm),tang)/.54)
    beta=.25*np.tanh(np.arctan2(dot(h,side),tang)/.25)
    long=unit(v+np.tan(alpha)[:,None]*norm+np.tan(beta)[:,None]*side)
    ref=projected(norm,long)
    r[k+2]=basis(palm_long,palm_z,long,ref)
    swim_fingers(r,k+2,s,.092+.078*ease(angle(u,v),.4,1.63))
def body(pose):
    n=len(pose)
    roll,axis,hips,front,neck,gaze=[pose[:,i] for i in range(1,7)]
    chest=unit_tilt(axis,roll)
    pelvis=pitch(hips,front)
    r={0:np.broadcast_to(ID,(n,3,3))}
    r[1]=blend(pelvis,chest,.16)
    r[3]=chest
    r[2]=blend(r[1],chest,.56)
    # Keep the column slightly curved. Correct *part* of the stem residual so
    # that shoulder travel and head height survive the new body proportions.
    target=unit(.84*roll+.16*neck)
    diag=unit(mv(r[1],L[2])+mv(r[2],L[3])+mv(r[3],L[6]+L[7]+L[32]+L[33])*.5)
    d=limit_mag(rotvec(align(diag,target)),.21)
    r[2]=expv(.86*d)@r[2]
    r[3]=expv(.42*d)@r[3]
    r[5]=align(mv(chest,EZ),gaze)@chest
    r[4]=blend(chest,r[5],.54)
    tilt=limit_mag(rotvec(align(mv(r[4],unit(L[5])),neck)),.30)
    r[4]=expv(.41*tilt)@r[4]
    for s,j,k,l in ((-1,7,7,69),(1,13,33,83)):
        u,v,h,th,sh,toe=[pose[:,j+t]for t in range(6)]
        # Rotate the clavicle with the reach. This matters on the narrow AC02
        # shoulders and keeps a bent elbow from collapsing into the ear.
        high=smooth(ease(dot(u,roll),-.38,.98),2.12)
        fore=smooth(dot(u,mv(chest,EZ)),1.69)
        hint=unit(s*axis+roll*(-.30+.61*high)[:,None]+mv(chest,EZ)*(.073+.31*fore)[:,None])
        r[k-1]=align(mv(chest,unit(L[k])),hint)@chest
        edge=hinge_plane(u,v,axis,False)
        r[k]=basis(L[k+1],cross(L[k+1],EZ),u,edge)
        palm(pose,j,s,edge,r,k)
        edge=hinge_plane(th,sh,hips,True)
        r[l]=basis(L[l+1],EX,th,edge)
        ankle=mv(align(th,sh),edge)
        r[l+1]=basis(L[l+2],EX,sh,ankle)
        foot=mv(align(sh,toe),ankle)
        r[l+2]=basis(L[l+3],EX,toe,foot)
        r[l+3]=r[l+2]
    return r
def integrate(v,dt=1/HZ):
    d=.5*dt*(v[:-1]+v[1:])
    return np.concatenate((np.zeros_like(v[:1]),np.cumsum(d,0)),axis=0)
def animate(y,path,basis_world):
    r=body(y)
    for j in ids:r[j]=basis_world@r[j]
    return fixq(from_world(path+mv(basis_world,y[:,0]),r))
def sink(kind,pace):
    return dict(crawl=.098,breast=.21,tread=.376,submerge=.762,side=.302)[kind]+0.*pace
@dataclass
class Swim:
    x:np.ndarray
    time:np.ndarray
    phase:np.ndarray
    path:np.ndarray
    basis:np.ndarray
    fields:np.ndarray
    water:float
