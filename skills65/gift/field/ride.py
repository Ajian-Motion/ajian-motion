"""Neutral skeleton cycling. Geometry and 4-point contact projection only.
One riding network supplies the body targets.
"""
from __future__ import annotations
import numpy as np
from pathlib import Path
from dataclasses import dataclass,replace
from functools import lru_cache
from typing import Optional
from types import SimpleNamespace as Frame
from scipy.interpolate import CubicSpline,PchipInterpolator
import cadence as cd
from rider import controls,field
from cadence import Contact,TAU,HERE
from kin12 import (T,L,par,ids,ID,EX,EY,EZ,unit,tr,mv,dot,length,cross,angle,expv,rotvec,align,blend,
                   basis,xyz,ry,frame,V,smooth,ease,RAD,fixq,fk,from_world)
HZ=60.
@dataclass(frozen=True)
class FrameSpec:
    """Rider layout, scaled for this rig. Origin at the crank spindle."""
    grip_span:float=.248
    bar_height:float=.579
    bar_reach:float=.393
    seat_height:float=.627
    seat_back:float=.114
    crank_length:float=.153
    pedal_width:float=.124
    bracket_height:float=.306
    rear:float=.443
    front:float=.613
    radius:float=.325
    def contact(self):
        return Contact(self.grip_span/.88,self.bar_height/.91,self.bar_reach/.884,self.seat_height,self.seat_back)
CITY=FrameSpec(.221,.674,.282,.605,.166,radius=.314)
TRAIL=FrameSpec(.262,.576,.405,.629,.111)
DROP=FrameSpec(.165,.515,.503,.675,.102)
def full(a,n):return np.broadcast_to(np.asarray(a,float),(n,))
def integral(a):
    d=(a[:-1]+a[1:])*(.5/HZ)
    return np.concatenate((np.zeros_like(a[:1]),np.cumsum(d,axis=0)),axis=0)
def perpendicular(d,x):return d-x*dot(x,d)[...,None]
def reach(a,t,guide,k):
    """Two segments, analytic positive-radius solution with a continuous pole."""
    l=length(L[k+1]);m=length(L[k+2])
    d=t-a;direct=unit(d)
    reach=length(d)
    value=np.clip(reach,abs(l-m)+.001,l+m-.00036)
    along=(value*value+l*l-m*m)/(2*value)
    height=np.sqrt(np.maximum(.0,l*l-along**2))
    axis=unit(perpendicular(guide,direct))
    center=a+direct*along[:,None]+axis*height[:,None]
    return center,a+direct*value[:,None]
def lat_up(lat,up):
    z=unit(cross(lat,up));return np.stack((cross(up,z),up,z),axis=-1)
def lat_face(lat,face):
    y=unit(cross(face,lat));return np.stack((lat,y,cross(lat,y)),axis=-1)
def wrap0(theta):return np.arctan2(np.sin(theta),np.cos(theta))
def contact_point(shape,s,w):
    """The underside of the ball of the foot, plus pedal thickness."""
    return L[w]+np.array([s*.003,-T[w,1]+.001,.011])
@lru_cache(2)
def handle_data(w):
    g=cd.weights('handle')
    return [CubicSpline(g['angle'],g[str(w)+k],axis=0) for k in ('p','u','d')]+[g[str(w)+'b'],g[str(w)+'l']]
def lean_frame(a,stem):
    axis=unit(cross(a,stem))
    return np.stack((cross(stem,axis),stem,axis),axis=-1)
def shoulder_pose(y,start):
    trunk,bar,pel,face,neck,look=[y[:,i]for i in range(1,7)]
    body=lat_up(bar,trunk)
    root=lat_face(pel,face)
    r={0:np.broadcast_to(ID,(len(y),3,3))}
    r[1]=blend(root,body,.14)
    r[2]=blend(r[1],body,.67)
    r[3]=body
    dir0=unit(mv(r[1],L[2])+mv(r[2],L[3])+mv(body,.5*(L[6]+L[7]+L[32]+L[33])))
    adj=rotvec(align(dir0,trunk))
    r[2]=expv(adj*.91)@r[2];r[3]=expv(adj*.42)@r[3]
    r[5]=align(mv(body,EZ),look)@body
    r[4]=blend(r[3],r[5],.56)
    # Neck position is a direction cue. Never let a single head marker
    # replace the independent gaze channel.
    r[4]=expv(.25*rotvec(align(mv(r[4],unit(L[5])),neck)))@r[4]
    return r
def arm(r,y,root,handle,turn,s):
    # See grip12 hand calibration. Position the hand first, then optimise
    # elbow and palm together while keeping the shaft in the fist.
    k=7 if s<0 else 33;w=k+2
    origin,roll,fing,b0,hand_axes=handle_data(w)
    n=len(y);z=np.zeros(n)
    j=7 if s<0 else 10
    guide=y[:,j]
    shoulder0=root+mv(r[1],L[2])+mv(r[2],L[3])+mv(r[3],L[k-1])
    clav0=mv(r[3],L[k])
    low=unit(handle-shoulder0-clav0)
    clav=unit(unit(clav0)+.30*low)
    rest=clav.copy()
    shoulder=shoulder0+clav*length(L[k])
    bias=mv(turn,V(s*.366+z,-.34,-.56))
    tilt=z.copy();a=z+.32
    for step in range(6):
        R=turn@xyz(a)
        t=handle-mv(R,origin(tilt))
        d=t-shoulder0;line=unit(d);q=length(d)
        # Let the shoulder blade travel towards a distant bar *before* the
        # elbow locks. This absorbs body sway without a clipped reach.
        b=length(L[k]);maximum=length(L[k+1])+length(L[k+2])-.018
        c=(q*q+b*b-maximum**2)/np.maximum(2*b*q,1e-6)
        desired=np.arccos(np.clip(c,-.999,.995))
        natural=angle(rest,line)
        alpha=np.maximum(.042,natural-.163*np.logaddexp(0.,(natural-desired)/.163))
        alpha=smooth(alpha,1.35)
        clav=line*np.cos(alpha)[:,None]+unit(perpendicular(rest,line))*np.sin(alpha)[:,None]
        shoulder=shoulder0+clav*b
        direction=unit(t-shoulder)
        ref=perpendicular(guide,direction)
        tangent=unit(smooth(ref+.130*perpendicular(bias,direction),1.52))
        elbow,wr=reach(shoulder,t,tangent,k)
        fore=unit(wr-elbow)
        if step==5:break
        f=mv(tr(turn),fore)
        orient=np.clip(np.arctan2(-f[:,1],np.maximum(.004,f[:,2]))-.082,-.62,1.28)
        drift=np.clip(-s*np.arcsin(np.clip(f[:,0],-.64,.64)),-.66,.66)
        tilt=.24*tilt+.76*(.17*smooth(drift,2.2)+.83*smooth(drift,10.3))
        a=.29*a+.71*smooth(orient,2.48)
    r[k-1]=align(clav0,clav)@r[3]
    u=unit(elbow-shoulder)
    edge=unit(cross(u,fore))
    r[k]=basis(L[k+1],cross(L[k+1],EZ),u,edge)
    hand=R@expv(roll(tilt))@b0
    inter=basis(L[k+2],cross(L[k+2],EZ),fore,edge)
    axis=unit(mv(hand,unit(L[k+2])))
    wrist=align(axis,fore)@hand
    r[k+1]=blend(inter,wrist,.67)
    r[k+2]=hand
    for j,rel in enumerate(np.moveaxis(expv(fing(tilt)),1,0),w+1):
        r[j]=r[par[j]]@rel
    return Frame(offset=mv(tr(hand),mv(R,origin(tilt))),flex=angle(fore,mv(hand,hand_axes[:,0]))/RAD,
             extend=length(wr-t),origin=shoulder,target=handle,tilt=tilt,
             natural=shoulder0+rest*length(L[k]),wrist=t)
def solve(shape:FrameSpec,y,theta,steer,standing):
    # Condition directions before contact projection; do not filter pedal or
    # handle constraints. The same path applies to measured and inferred body.
    y=smooth(y,1.14)
    y[:,[2,3,4,7,10]]=smooth(y[:,[2,3,4,7,10]],1.12)
    y[:,1:]=unit(y[:,1:])
    n=len(theta)
    root=y[:,0].copy()
    a=standing[:,None]
    # Recenter measured seated pelvis on the selected saddle. Retain small
    # load oscillations, instead of translating the entire saddle sideways.
    bias=root-smooth(root,18.)
    seat=V(.023*np.tanh(root[:,0]/.023),shape.seat_height+.006*np.tanh(.83*bias[:,1]/.006),-shape.seat_back+bias[:,2])
    hold=root.copy()
    x=hold[:,0]
    hold[:,0]=x-.034*np.logaddexp(0.,(x-.179)/.034)+.034*np.logaddexp(0.,(-.179-x)/.034)
    hold[:,1]=hold[:,1]-.020*np.logaddexp(0.,(hold[:,1]-.768)/.020)
    h0=shape.seat_height+.054
    hold[:,1]=h0+.010*np.logaddexp(0.,(.95*hold[:,1]+.039-h0)/.010)
    z0=-shape.seat_back-.045
    hold[:,2]=z0+.011*np.logaddexp(0.,(hold[:,2]-z0)/.011)
    root=seat+(hold-seat)*a
    r=shoulder_pose(y,root)
    support={};z=np.zeros(n);eps=.00054
    # The feet define opposite ends of one crank, with a free-pitch platform.
    for s,j,k in [(-1,7,69),(1,10,83)]:
        toe=y[:,j+2]
        psi=np.clip(smooth(np.arctan2(-toe[:,1],toe[:,2]),1.34),-.286,.86)
        yaw=np.clip(smooth(np.arctan2(toe[:,0],toe[:,2]),1.6),-.164,.164)
        shoe=ry(yaw)@xyz(psi)
        pad=V(z+s*shape.pedal_width,-s*shape.crank_length*np.cos(theta),-s*shape.crank_length*np.sin(theta))
        offset=contact_point(shape,s,k+3)
        ankle=pad+mv(shoe,.013*EY-offset)
        hipoff=mv(r[1],L[k])
        delta=ankle-root-hipoff
        max_leg=(length(L[k+1])+length(L[k+2])-eps)
        cap=ankle[:,1]-hipoff[:,1]+np.sqrt(np.maximum(.06,max_leg**2-delta[:,0]**2-delta[:,2]**2))
        support[s]=Frame(k=k,hip=hipoff,foot=shoe,angle=psi,target=ankle,point=pad,offset=offset,cap=cap,pole=y[:,j+1])
    cap=np.minimum(support[-1].cap,support[1].cap)
    required=np.maximum(.0,root[:,1]-cap)
    relief=np.maximum(required,smooth(required,1.8))
    root[:,1]-=relief
    for s,t in support.items():
        k=t.k;hip=root+t.hip
        direct=unit(t.target-hip)
        guide=unit(smooth(perpendicular(t.pole,direct)+perpendicular(V(.053*s+z,0.,.151),direct),1.08))
        knee,ankle=reach(hip,t.target,guide,k)
        u,v=unit(knee-hip),unit(ankle-knee)
        axis=unit(cross(u,v))
        r[k]=basis(L[k+1],EX,u,axis)
        r[k+1]=basis(L[k+2],EX,v,axis)
        r[k+2]=r[k+3]=t.foot
    handle=V(z,shape.bar_height,shape.bar_reach)
    bar=ry(steer)
    def contact_pass():
        return {s:arm(r,y,root,handle+mv(bar,V(z+s*shape.grip_span,0.,-.014)),bar,s) for s in (-1,1)}
    hands=contact_pass()
    # The bars are coupled: a long reach of one arm changes the position of
    # both shoulders. Solve for a small common chest rotation, using the
    # instantaneous derivative of each shoulder-to-wrist range about the spine.
    # Rest lengths are kept exact rather than stretching a bone to reach.
    pivot=root+mv(r[1],L[2])
    for step in range(3):
        G=[];d=[]
        for s,hand in hands.items():
            delta=hand.wrist-hand.natural
            G.append(cross(hand.natural-pivot,unit(delta)))
            d.append(.010*np.logaddexp(0.,(length(delta)-(.404 if step==0 else .419))/.010))
        g=np.stack(G,1);d=np.stack(d,1)
        if np.max(d)>.00001:
            eta=np.linalg.solve(tr(g)@g+.0029*ID,mv(tr(g),d)[...,None])[...,0]
            eta=smooth(eta,2.4)
            eta*=np.minimum(1.,(.293 if step==0 else .152)/np.maximum(1.e-6,length(eta)))[:,None]
            bend=expv(eta)
            for j in (2,3):r[j]=bend@r[j]
            r[4]=expv(.47*eta)@r[4]
            hands=contact_pass()
        else:break
    return Frame(root=root,r=r,base=y,feet=support,hands=hands,relief=relief,bar=bar,center=handle)
def route(shape,control,theta,rate,speed,heading=0.,grade=0.,bank_auto=True):
    n=len(theta)
    yaw=heading*RAD+integral(rate)
    roll_train=np.arctan2(control.root[:,0]-smooth(control.root[:,0],20.),.973)*.74
    roll_to_bend=-np.arctan2(speed*rate,9.81)
    roll=roll_to_bend+roll_train if bank_auto else 0.*theta
    pitch=-np.arctan(grade)
    terrain=ry(yaw)@xyz(pitch)
    bike=terrain@xyz(0.,0.,roll)
    # Rolling contact about the wheel base, rather than around the pelvis.
    ground=integral(mv(terrain,EZ)*speed[:,None])
    spindle=ground+mv(bike,EY*shape.bracket_height)
    root=spindle+mv(bike,control.root)
    rr={0:np.broadcast_to(ID,(n,3,3))}
    for k in ids:rr[k]=bike@control.r[k]
    x=fixq(from_world(root,rr))
    return Frame(x=x,bike=bike,axis=terrain,wheel=integral(speed/shape.radius),
                 origin=spindle,roll=roll,t=np.arange(n)/HZ,control=control,shape=shape,phase=theta,speed=speed)
@dataclass(frozen=True)
class Ride:
    seconds:float=5.0
    rpm:float=73.
    stand:float=0.
    frame:FrameSpec=TRAIL
    speed:Optional[float]=None
    grade:float=0.
    direction_rate:float=0.
    compact:float=.55
    start:float=0.
    phase:float=0.
    effort:Optional[float]=None
    brake:Optional[float]=None
    front_fraction:float=.18
    pressure:float=.63
    position:Optional[float]=None
    free:Optional[float]=None
def combined(cmd,n,th,c,cad,state,omega,v,steering,lean,grade,steer,drive):
    glide=1.-ease(cad,7.,59.) if cmd.free is None else full(cmd.free,n)
    prep=full(cmd.position,n) if cmd.position is not None else np.zeros(n)
    anticipate=np.clip(np.gradient(prep)*HZ*.38,-1.,1.)
    power=(.18+.82*state)*(1.-glide)*drive+glide*ease(v,2.78,5.86)
    pocket=full(cmd.compact,n)*state
    brake=full(cmd.brake,n) if cmd.brake is not None else np.zeros(n)
    cadence_context=np.maximum(cad,58.+13.*state)
    X=controls(c,th,cadence_context,state,steer,lean,grade,power,pocket,glide,brake,
               cmd.front_fraction,cmd.pressure,prep,anticipate)
    # Learned strokes below cycling cadence are underdetermined. Ease only
    # the changing controls. The crank and wheel clocks are never filtered.
    free_change=smooth(abs(np.gradient(glide))*27.,11.).clip(.0,1.)
    if np.any(free_change>.00001):
        mask=[5,10,11,12,17,18]
        X[:,mask]=smooth(X[:,mask],12.2)
    y=field(X)
    if np.any(free_change>.00001):
        y[:,:7]+=free_change[:,None,None]*(smooth(y[:,:7],7.5)-y[:,:7])
        y[:,1:]=unit(y[:,1:])
    return y
def inner(cmd:Ride,model=None):
    if not .25<=cmd.seconds<=180.:raise ValueError('duration out of range')
    n=round(cmd.seconds*HZ)+1;shape=cmd.frame
    omega=full(cmd.direction_rate,n)*RAD
    state=full(cmd.stand,n);cad=full(cmd.rpm,n)
    if np.any((state<0)|(state>1))or np.any((cad<0)|(cad>145)):raise ValueError('check cadence/seat')
    th=cmd.phase+integral(cad*TAU/60.)
    v=full(cmd.speed,n)if cmd.speed is not None else .053*cad
    steering=np.arctan2(omega*(shape.rear+shape.front),np.maximum(.5,v))
    lean=np.clip(np.arctan2(v*omega,9.81)/(.51),-1.,1.)
    grade=np.clip(cmd.grade/.18,-1.,1.)
    steer=np.clip(steering/(26.*RAD),-1.,1.)
    c=shape.contact()
    drive=ease(cad,68.,119.) if cmd.effort is None else full(cmd.effort,n)
    model=combined if model is None else model
    y=model(cmd,n,th,c,cad,state,omega,v,steering,lean,grade,steer,drive)
    ctl=solve(shape,y,th,steering,state)
    return route(shape,ctl,th,omega,v,cmd.start,cmd.grade)

def generate(cmd:Ride,model=None):
    # Time padding keeps the derivative well-defined at both animation cuts.
    # A complete cycle can be tiled without changing the elbow flexion.
    n=round(cmd.seconds*HZ)+1
    if not .25<=cmd.seconds<=175.:raise ValueError('duration out of range')
    margin=84
    def pad(x):
        if x is None:return None
        a=full(x,n)
        if not np.isfinite(a).all():raise ValueError('nonfinite command')
        return np.pad(a,(margin,margin),mode='edge')
    params={k:pad(getattr(cmd,k))for k in ['rpm','stand','direction_rate','speed','effort','compact','brake','position','free']}
    trip=inner(replace(cmd,seconds=(n-1+2*margin)/HZ,start=cmd.start-params['direction_rate'][0]*margin/HZ,
                       phase=cmd.phase-params['rpm'][0]*margin*TAU/(60*HZ),**params),model=model)
    def cut(value):
        if isinstance(value,Frame):
            return Frame(**{k:cut(v) for k,v in vars(value).items()})
        if isinstance(value,dict):return {k:cut(v)for k,v in value.items()}
        if isinstance(value,np.ndarray) and len(value)==n+2*margin:return value[margin:-margin].copy()
        return value
    v=cut(trip)
    origin=v.origin[0]-mv(v.bike[0],cmd.frame.bracket_height*EY)
    v.origin-=origin;v.x[:,:3]-=origin
    v.t-=v.t[0];v.wheel-=v.wheel[0]
    return v
