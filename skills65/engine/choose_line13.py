"""Register neighbouring action windows. Seek the same support phase,
heading and reach over a time window, not just the nearest frame. The
model sees only endpoint landmarks; contact checks see the full overlap.
"""
import os
from joint_phase13 import *
from lane_parts13 import *
from pathlib import Path
from functools import lru_cache
from types import SimpleNamespace as NS
import heapq
from scipy.special import expit

@lru_cache(6)
def models(path=None):
    base=Path(path)if path else Path(os.environ['AM12_MODELS'])/'Join'
    return (registration(base/'registration.npz'),registration(base/'pace.npz'))

JOINT=np.array([.2,.54,.34,.32,.44,.78,.32,.44,.78,.193,.98,1.85,.925,.193,.98,1.85,.925])
JOINT=JOINT/JOINT.sum()
CONTACTS=[11,12,15,16]
def ring(v):return ((v+.5)%1.)-.5
def head_at(a,k):
    v=a.v[k]
    return yaw(v)
def layout(a,b,span):
    pad=.317
    ax=np.where((a.t>=a.end+a.margin[1])&(a.t<=a.t[-1]-pad))[0]
    bx=np.where((b.t>=pad)&(b.t<=b.begin-b.margin[0]))[0]
    if not (len(ax)and len(bx)):raise ValueError('provide longer approach or exit handles')
    L=a.dist[ax]-np.interp(a.end,a.t,a.dist)
    R=np.interp(b.begin,b.t,b.dist)-b.dist[bx]
    for j in (L,R):
        if not np.all(j>=-.001):raise ValueError('reversed overlap window')
    n,m=len(L),len(R)
    spacing=L[:,None]+R
    # With insufficient booking, report the shortfall explicitly.
    goal=np.clip(span,spacing.min(),spacing.max())
    err=abs(spacing-goal)
    balance=abs(L[:,None]-.51*spacing)/max(.81,goal)
    h0=wrap(a.leave-b.arrive)
    mismatch=wrap(head_at(a,ax)[:,None]-head_at(b,bx)-h0)
    tau=h0+np.clip(mismatch,-.049,.049)*.839
    theta=abs(wrap(mismatch+h0-tau))
    diff=abs(a.speed[ax,None]-b.speed[bx])
    clock=a.exit is not None and b.entry is not None
    phase=abs(ring(a.exit[ax,None]-b.entry[bx])) if clock else np.zeros_like(err)
    # The fixed control splits the required distance symmetrically.
    anchor=err/max(.43,goal*.096)+1.26*balance
    fixed=np.argmin(anchor)
    pick=err/max(.517,goal*.129)+.287*balance
    return NS(ia=ax,ib=bx,span=span,step=spacing,tau=tau,theta=theta,vel=diff,clock=clock,phase=phase,n=n,m=m,
              anchor=int(fixed),balance=balance,error=err,cost=pick)

def basic(a,b,z):
    # Evaluate the rough alignment on a subset of major joints.
    group=np.array([1,2,4,5,7,8,10,11,14,15])
    w=JOINT[group];w=w/w.sum()
    dA=a.relative[z.ia][:,group]
    dB=b.relative[z.ib][:,group]
    anchor=ry(wrap(a.leave-b.arrive))
    movingA=a.dv[z.ia][:,group]
    movingB=b.dv[z.ib][:,group]
    dist=np.sum(length(dA[:,None]-mv(anchor,dB)[None])*w,axis=2)
    dv=np.sum(length(movingA[:,None]-mv(anchor,movingB)[None])*w,axis=2)
    mid=abs((a.x[z.ia,1,None]-a.level)-b.x[z.ib,1])
    pose=dist+.83*mid
    return NS(pose=pose,dv=dv,simple=pose+.043*dv,rate=pose+.048*dv+.566*z.phase+.043*z.vel+.138*z.theta+.051*z.cost)

def pool(z,q):
    # Always retain the fixed control and the best pure phase/speed/pose
    # alternatives. A diverse second pass keeps real near-contact samples.
    out=[z.anchor]
    styles=[(q.rate,35),(q.simple+.092*z.cost,13),
            (z.phase+.013*z.cost+.014*z.theta,13),
            (q.pose+.007*z.cost,7),(z.cost+.12*q.simple,9)]
    for value,count in styles:
        s=value.ravel()
        keep=min(len(s),count)
        out.extend(np.argpartition(s,keep-1)[:keep].tolist())
    outer=q.rate.copy()
    for n in range(13):
        at=np.argmin(outer)
        if not np.isfinite(outer.flat[at]):break
        out.append(int(at))
        i,j=np.unravel_index(at,outer.shape)
        outer[max(0,i-3):i+4,max(0,j-3):j+4]=np.inf
    return np.unique(out)

def learn(a,b,ix,jx,theta,engine):
    lookup,ranker=engine
    angles=[];metrics=[];timing=[];predict0=[];anchor=[]
    for g in (3,6):
        length0=max(2,round((g+1)*a.hz/30.))
        start=ix-length0//2
        end=jx+(length0-length0//2)
        s=descriptor(a.marks,start,-1,a.hz,a.level)
        r=descriptor(b.marks,end,1,b.hz,.0)
        y,prior,linear=features(s,r,g,lookup)
        # Quality of the time and the predicted motion are separate channels.
        timing.append(rank_motion(ranker,y))
        metrics.append(prior.match)
        z=wrap(prior.turn+s.h-r.h)
        angles.append(abs(wrap(z-theta)))
        da=s.o+mv(ry(s.h),prior.displacement)-mv(ry(theta),r.o)
        origin=a.x[ix,:3]-mv(ry(theta),b.x[jx,:3])
        anchor.append(da)
        predict0.append(length(flat(origin-da)))
    return NS(turn=np.mean(angles,0),instant=np.mean(timing,0),theta=np.mean(metrics,0),
              forecast=np.mean(predict0,0),anchor=np.mean(anchor,0))
def touch(A,B,AV,BV,level):
    # Feet are paired in anatomical order. A low, moving toe is not a
    # planted heel. The better contact in each pair determines the weight.
    height=np.array([.076,.021,.076,.021])
    def quality(pos,v):
        floor=pos[...,1]-height-level
        return np.exp(-(length(v)/.74)**2-(np.maximum(floor-.033,0.)/.08)**2)
    A=A[:,:,CONTACTS];B=B[:,:,CONTACTS];AV=AV[:,:,CONTACTS];BV=BV[:,:,CONTACTS]
    z=quality(A,AV);y=quality(B,BV)
    vote=np.sqrt(y*z)
    mismatch=abs(z-y).max(2).mean(1)
    delta=A-B
    n=np.sum(vote,(1,2))
    span=np.sum(delta*vote[:,:,:,None],(1,2))/np.maximum(n,.055)[:,None]
    pull=np.minimum(n/3.,.924)
    correction=span*pull[:,None]
    correction[:,1]=.0
    shift=.047*np.tanh(correction/.047)
    off=length(flat(delta-shift[:,None,None]))
    drift=np.sum(off*vote,(1,2))/np.maximum(n,.15)
    return NS(snap=shift,drift=drift,disagree=mismatch,contact=n)

def match(a,b,span,engine):
    z=layout(a,b,span)
    q=basic(a,b,z);ix=pool(z,q)
    x,y=np.unravel_index(ix,(z.n,z.m))
    i=z.ia[x];j=z.ib[y]
    get=lambda val:val[x,y]
    adjust=get(z.tau)
    H=ry(adjust);R=H[:,None,None]
    offsets=np.rint(np.linspace(-.146,.146,9)*a.hz).astype(int)
    ip=i[:,None]+offsets;jp=j[:,None]+offsets
    A=a.marks[ip];B=mv(R,b.marks[jp]);AV=a.dw[ip];BV=mv(R,b.dw[jp])
    turn=learn(a,b,i,j,adjust,engine)
    gap=A[:,:,0,:]-B[:,:,0,:]
    offset=.72*gap.mean(1)+.28*gap[:,4]
    offset[:,1]=a.level
    B=B+offset[:,None,None,:]
    patch=touch(A,B,AV,BV,a.level)
    fixed=offset.copy()
    offset+=patch.snap
    d=A-(B+patch.snap[:,None,None,:])
    mismatch=np.sum(length(d)*JOINT,2).mean(1)
    distance=np.std(gap,axis=1)
    relative=length(distance)
    dy=abs(gap[:,:,1]-a.level).mean(1)
    error_v=np.sum(length(AV-BV)*JOINT,2).mean(1)
    error_h=get(z.theta)
    cost=get(z.cost)
    phase=get(z.phase)
    speed=get(z.vel)
    anchor=(ix==z.anchor)
    # Distances are in metres. Scale perceptual effects by how many
    # seconds they will affect the blend. Do not let alignment confidence
    # override an observed stance or a specified course direction.
    state=(mismatch+.43*relative+.56*dy+.051*error_v+.057*speed+.133*error_h
           +.171*patch.disagree+.97*patch.drift)
    forecast=.221*np.minimum(turn.forecast,.36)+.082*np.minimum(turn.turn,.61)
    legacy=(.038*(1.-np.tanh(turn.theta/5.))+.036*cost+.56*forecast+.361*state)
    natural=(1.-np.tanh(turn.instant/5.))*.057+.068*cost+.73*forecast+.512*state
    phase_cost=.067*cost+state+.84*phase
    coupled=phase_cost+.315*forecast+(.011 if z.clock else .117)*(1.-np.tanh(turn.instant/4.))
    scores=dict(fixed=np.where(anchor,.046*cost+state,1.e4),nearest=get(q.pose)+.042*cost,
                overlap=state+.067*cost,plain=state+.067*cost,phase=phase_cost,coupled=coupled,
                learned=natural,legacy=legacy)
    return NS(a=a,b=b,native=z.clock,column=ix,plans=scores,goal=span,
        rough=z.n*z.m,evaluated=len(ix),i=i,j=j,yaw=adjust,shift=offset,fixed_shift=fixed,
        stride=get(z.step),phase=phase,rate=turn.instant,reliability=turn.theta,
        advance=turn.forecast,turn=turn.turn,diff=state,gap=mismatch,
        heading=error_h,dv=error_v,direct=speed,span=get(z.error),contact=patch.contact,conflict=patch.disagree,
        drift=patch.drift,root=relative)

def select_join(c,style,slot=None):
    values=c.plans[style]
    best=int(np.argmin(values))if slot is None else int(slot)
    node=lambda k:getattr(c,k)[best]
    offset=c.shift if style not in ('fixed','nearest','plain')else c.fixed_shift
    costs={k:float(node(k)) for k in ['stride','phase','rate','reliability','advance','turn','diff','gap','heading','dv','direct',
              'span','contact','conflict','drift','root']}
    return NS(a=c.a,b=c.b,i=int(node('i')),j=int(node('j')),label=style,phase=costs['phase'],
              yaw=float(node('yaw')),shift=offset[best].copy(),data=costs,cost=float(values[best]),
              coarse=c.rough,refined=c.evaluated,goal=c.goal,best=best,chosen=int(node('column')))
