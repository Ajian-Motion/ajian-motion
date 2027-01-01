"""Reach the bend with room for the held object. A compact one-turn planner,
not scene navigation. The table is fixed before the movement is solved."""
from dataclasses import replace
from types import SimpleNamespace as NS
import numpy as np
from scipy.interpolate import PchipInterpolator
from kin12 import RAD,ry,flat,mv,smooth
from objects12 import stand_table
def fixture(table):
    if len(table)!=6 or not np.isfinite(table).all():raise ValueError('table [x,z,width,depth,yaw_deg,height]')
    x,z,w,d,y,h=table
    if min(w,d)<.223 or max(w,d)>3.55 or not .13<=h<=1.54:raise ValueError('table size outside range')
    return NS(c=np.array([x,z]),r=ry(y*RAD)[[0,2]][:,[0,2]],w=w,d=d,h=h,y=y*RAD)
def clearance(xz,f):
    u=(xz-f.c)@f.r
    s=abs(u)-.5*np.array([f.w,f.d])
    return np.linalg.norm(np.maximum(s,.0),axis=-1)+np.minimum(np.max(s,axis=-1),.0)
def scan(a,f):
    q=a.p
    i=(a.t>=a.go-.44)&(a.t<=a.arrive+.20)
    place=clearance(flat(a.root[i]),f)-.234
    hand=clearance(flat(a.itemCenter[i]),f)-(.038+.49*np.hypot(q.width,q.depth))
    return float(min(place.min(),hand.min()))
def with_table(a,f):
    center=np.array([f.c[0],.0,f.c[1]])
    a.scene['blocks']+=stand_table(center,f.h,f.y,f.w,f.d)
def pose_candidates(a,f,margin):
    # Keep the existing length clock and initial contact. Test changes in
    # the steering profile, with an extra cost for a change at the finish.
    q=a.p;angle=q.turn
    step=np.linspace(0.,1.,149)
    tau=(step[:-1]+step[1:])*.5
    dh=np.gradient(a.fraction,a.t)
    ds=q.speed/max(1.e-5,np.quantile(dh,.952))
    knots=np.array([0.,.105,.238,.364,.491,.625,.751,.874,1.])
    source=np.array([.0,.164,.491,.853,1.])
    levels=np.array([.0,.024,.513,.966,1.])
    basis=PchipInterpolator(source,levels)
    normal=basis(tau)
    candidates=np.array([(skew,sharp,extra)
        for extra in (.0,.042,.084,.126,.181,.235)
        for sharp in (0.,.126,.248,.359)
        for skew in (.0,.033,.066,.099,.132,.174,.216)])
    skew,sharp,extra=candidates.T
    interp=(knots[None,:]-.491-skew[:,None])/(1.-sharp[:,None])+.491
    shape=basis(np.clip(interp,0.,1.))
    # A longer entry lets the outside shoulder lead away from the corner.
    shoulder=np.exp(-((knots[None,:]-.252-skew[:,None]*.4)/.195)**2)
    shape-=extra[:,None]*shoulder
    shape[:,0]=0.;shape[:,-1]=1.
    shape*=angle
    spl=PchipInterpolator(knots,shape,axis=1)
    bearing=a.depart+spl(tau)*RAD
    b0=a.depart+normal*angle*RAD
    def direction(b):return np.stack([np.sin(b),np.cos(b)],-1)
    delta=np.cumsum((direction(bearing)-direction(b0))*ds/len(tau),axis=1)
    # Sample the original moving body, preserving its oscillation and load.
    lo=np.searchsorted(a.fraction,tau)
    lo=np.clip(lo,0,len(a.t)-1)
    root=flat(a.root[lo])
    error=bearing-b0
    item=flat(a.itemCenter[lo])-root
    sx=np.cos(error)*item[:,0]+np.sin(error)*item[:,1]
    sz=np.cos(error)*item[:,1]-np.sin(error)*item[:,0]
    parcel=np.stack([sx,sz],-1)
    swing=root+delta
    A=clearance(swing,f)-.234
    B=clearance(swing+parcel,f)-(.038+.49*np.hypot(q.width,q.depth))
    room=np.minimum(A,B).min(axis=1)
    peak=np.max(abs(spl(tau,1)),axis=1)*q.speed/ds
    jerk=np.max(abs(spl(tau,2)),axis=1)*(q.speed/ds)**2
    # Gentle, low-amplitude choices win once the corner is clear.
    changes=np.linalg.norm(delta[:,-1],axis=1)
    cost=(.6*extra+sharp*.31+.36*skew+.42*changes+
          .008*np.maximum(.0,peak-106.)+.0017*np.maximum(.0,jerk-224.)+
          11.*np.maximum(.0,margin+.026-room)+.069*np.max(abs(error),axis=1))
    rank=np.argsort(cost)
    for k in rank:
        if peak[k]>155 or max(abs(shape[k]))>148.:continue
        opts=tuple((float(u),float(rot))for u,rot in zip(knots,shape[k]))
        yield replace(q,turn=0.,bends=opts,departure=a.depart/RAD,
            lead='left'if a.left<0 else'right'),float(room[k]),float(peak[k])
def around(q,make,table,margin=.086,plan=True):
    f=fixture(table)
    if q.bends or abs(q.turn)<43. or abs(q.turn)>124. or q.travel<1.18:raise ValueError('single corner requires a turn and space for approach')
    if not .0<=margin<=.262:raise ValueError('corner margin in metres')
    x,a=make(q)
    before=scan(a,f)
    best=(before,x,a)
    predicted=before
    tried=0
    if plan and before<margin:
        for candidate,approx,rate in pose_candidates(a,f,margin):
            if tried>3 or (tried and approx<margin*.75):break
            body,b=make(candidate);tried+=1
            measured=scan(b,f)
            if measured>best[0]:
                best=(measured,body,b)
                predicted=approx
            if measured>=margin-.012:break
    after,x,b=best
    if plan and after<max(.0,margin-.049):raise ValueError('no clean path in this family; give the carrier more room')
    b.desk=dict(center=[float(f.c[0]),.0,float(f.c[1])],angle=f.y,width=f.w,depth=f.d,height=f.h,
          gap=after,raw=before,approx=predicted,attempts=tried)
    if b is not a:
        b.events=[e for e in b.events if e[0]!='换向']
        b.events.append(['绕过桌角',float(b.mid)])
        b.events.sort(key=lambda v:v[1])
    return x,b
