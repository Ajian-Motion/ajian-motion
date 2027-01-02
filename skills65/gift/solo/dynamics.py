"""Offline prop dynamics. Distances in metres, time in seconds, about +Y for yaw."""
from types import SimpleNamespace as Record
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import brentq
from am import (HZ,Rigid,EX,EY,EZ,ID,RAD,PI,arr,vec,V,mv,tr,unit,length,flat,angle,frame,
                dot,cross,quat,mat,rotvec,expv,align,ry,xyz,degrees,smoother,mix,smooth)
from control import guide,phase,shift_time

def _time(t):
    t=np.asarray(t,dtype=float)
    if len(t)<3 or t.ndim!=1 or not np.isfinite(t).all() or not np.all(np.diff(t)>0):
        raise ValueError('invalid times')
    return t

def at(t,curve,stamp):
    """Evaluate value and derivative of the hand/prop path at the contact time."""
    t=_time(t)
    if not t[0]<=stamp<=t[-1]:raise ValueError('time outside clip')
    f=CubicSpline(t,vec(curve,len(t)),axis=0)
    return f(stamp),f(stamp,1)

def flight(t,send,catch,release,receive,*,windup=.18,cushion=.13,bounce=None,gravity=9.81):
    """The endpoints may both move. Match the position and velocity through
    release and catch. Optional bounce is (height of ball centre, restitution).
    Returns the centre, exact velocities and any impact time.
    """
    t=_time(t)
    if not (t[0]<=release<receive<=t[-1]) or gravity<=0 or min(windup,cushion)<0:
        raise ValueError('invalid flight interval')
    a,va=at(t,send,release);b,vb=at(t,catch,receive)
    span=receive-release
    g=gravity*EY
    v0=(b-a)/span+g*span*.5;v1=v0-g*span
    s=(t-release)[:,None]
    centre=a+v0*s-.5*g*s*s
    impact=None
    if bounce is not None:
        y,restitution=bounce
        if y>=min(a[1],b[1]) or not 0<restitution<=1.:
            raise ValueError('bounce must be below the two hand points with restitution in (0,1]')
        def loss(q):
            dt=span-q
            return restitution*((a[1]-y)/q+.5*gravity*q)-((b[1]-y)/dt+.5*gravity*dt)
        r=brentq(loss,span*1.e-6,span*(1.-1.e-6))
        v0[1]=(y-a[1])/r+.5*gravity*r
        after=-restitution*(v0[1]-gravity*r)
        v1[1]=after-gravity*(span-r)
        impact=release+r
        u=t-impact
        centre[:,1]=np.where(u<0,a[1]+v0[1]*s[:,0]-gravity*s[:,0]**2*.5,y+after*u-gravity*u**2*.5)
    # The correction vanishes with its first two derivatives away from contact.
    left=vec(send,len(t)).copy();right=vec(catch,len(t)).copy()
    if windup:
        q=np.clip((release-t)/windup,0.,1.)
        left+=((t-release)*(1.-q)**3*(1.+3*q))[:,None]*(v0-va)
    if cushion:
        q=np.clip((t-receive)/cushion,0.,1.)
        right+=((t-receive)*(1.-q)**3*(1.+3*q))[:,None]*(v1-vb)
    centre=np.where((t<release)[:,None],left,np.where((t>receive)[:,None],right,centre))
    return Record(center=centre,release=release,receive=receive,impact=impact,launch=v0,arrival=v1)

def spin(t,axis,turns,begin,end,*,accel=False):
    t=_time(t);axis=np.asarray(axis,float)
    if not begin<end or axis.shape!=(3,)or length(axis)<1.e-6:raise ValueError('expected axis and increasing interval')
    u=np.clip((t-begin)/(end-begin),0.,1.)
    if accel:u=smoother(u)
    return expv(unit(axis)*((2*PI*turns)*u)[:,None])

def hinge(t,pivot,offset,axis,angle,*,base=ID):
    """Rigid rotation around any fixed or animated pivot; angle in degrees."""
    t=_time(t);u=vec(axis,len(t))
    if (length(u)<.0001).any():raise ValueError('pivot axis is degenerate')
    rotation=expv(unit(u)*(arr(angle,len(t))*RAD)[:,None])@base
    return Rigid(vec(pivot,len(t))+mv(rotation,offset),rotation)

def slide(t,origin,axis,distance,*,basis=ID):
    t=_time(t);d=vec(axis,len(t))
    if (length(d)<.001).any():raise ValueError('axis is degenerate')
    return Rigid(vec(origin,len(t))+unit(d)*arr(distance,len(t))[:,None],basis)

def between(start,end,axis=EY):
    """Midpoint and orientation of a constant-length link, plus the implied length."""
    a,b=np.broadcast_arrays(start,end);span=b-a
    if np.min(length(span))<1e-6:raise ValueError('zero length link')
    return Rigid(.5*(a+b),align(axis,span)),length(span)

def pendulum(t,hand,offset,*,length_m=None,damping=.32,limit=30.,heading=0.,smoothness=.046,stiffness=1.):
    """Damped small-angle load suspended from a moving handle. Only horizontal
    acceleration and gravity drive swing. Use a second independent load for bags.
    """
    t=_time(t);n=len(t)
    if not .03<=damping<=1.8 or not 0<limit<78 or stiffness<=0:raise ValueError('invalid swing limits')
    p=vec(hand,n)
    if length_m is None:length_m=float(length(offset))
    if length_m<.04:raise ValueError('invalid pendulum length')
    dt=np.median(np.diff(t))
    x=smooth(p,smoothness/dt)
    acc=np.gradient(np.gradient(x,t,axis=0),t,axis=0)
    acc[:,1]=0
    freq=np.sqrt(9.81*stiffness/length_m)
    force=-acc/length_m
    pos=np.zeros_like(x);vel=np.zeros(3)
    for i in range(1,n):
        # Implicit integration remains stable under short handles and time scaling.
        h=t[i]-t[i-1];den=1.+h*freq*(2*damping+h*freq)
        vel=(vel+h*(force[i]-pos[i-1]*freq**2))/den
        pos[i]=pos[i-1]+h*vel
    u=length(pos);max_swing=limit*RAD
    slope=pos*np.divide(max_swing*np.tanh(u/max_swing),u,out=np.ones_like(u),where=u>1.e-10)[:,None]
    r=expv(cross(-EY,slope))@ry(arr(heading,n)*RAD)
    return Rigid(p+mv(r,offset),r)

def axle(t,center,*,radius,heading=0.,offset=(0.,0.,0.),camber=0.):
    """Roll about +X under a forward (+Z) path. Inside and outside wheels travel
    different distances during a turn, computed from each wheel's actual centre.
    """
    t=_time(t);yaw=arr(heading,len(t))*RAD
    if radius<=0:raise ValueError('wheel radius')
    pivot=ry(yaw)@degrees(z=arr(camber,len(t)))
    pos=vec(center,len(t))+mv(pivot,offset)
    fwd=mv(ry((yaw[1:]+yaw[:-1])*.5),EZ)
    arc=np.r_[0.,np.cumsum(dot(fwd,np.diff(pos,axis=0)))]
    return Rigid(pos,pivot@xyz(arc/radius))

def bend_rope(t,a,b,size,links=12,*,gravity=-EY):
    """Equal rigid links along a sagging circular arc. Endpoints remain attached.
    Use an articulated chain where a single rigid bar would visibly stretch.
    """
    t=_time(t);a=vec(a,len(t));b=vec(b,len(t));d=b-a
    span=length(d)
    if links<2 or size<=0 or np.any(span>size+.00001)or np.any(span<size*.48):
        raise ValueError('need endpoint separation from .48 to 1.00 of the rope length')
    dx=unit(d);g=vec(gravity,len(t))
    sag=unit(g-dx*dot(dx,g)[:,None])
    if np.min(length(sag))<.9:raise ValueError('expected gravity across rope')
    # Exact chord ratio for equal angles on a polygonal arc.
    left=0.*span;right=np.full_like(span,2.15)
    for _ in range(29):
        angle=(left+right)*.5
        ratio=np.sinc(angle/PI)/np.sinc(angle/(PI*links))
        left=np.where(ratio>span/size,angle,left)
        right=np.where(ratio>span/size,right,angle)
    phi=(left+right)[:,None]*.5*(1.-(np.arange(links)+.5)*2./links)
    ds=(np.cos(phi)[:,:,None]*dx[:,None]+np.sin(phi)[:,:,None]*sag[:,None])*(size/links)
    nodes=np.concatenate((a[:,None],a[:,None]+np.cumsum(ds,axis=1)),axis=1)
    if np.max(length(nodes[:,-1]-b))>2.e-5:raise ValueError('rope closure')
    return [between(nodes[:,i],nodes[:,i+1])[0] for i in range(links)]

def exchange_space(t,start,end,*,pre=.35,post=.37):
    """Shared load and finger-ready windows. Load transfers only under dual support."""
    t=_time(t)
    if not (t[0]<=start-pre<start<end<end+post<=t[-1]):raise ValueError('handoff needs time at both ends')
    f=smoother(t,start,end)
    a=Record(on=1.-smoother(t,end,end+post),close=1.-smoother(t,end,end+.61*post),share=1.-f)
    b=Record(on=smoother(t,start-pre,start),close=smoother(t,start-.61*pre,start),share=f)
    return a,b
