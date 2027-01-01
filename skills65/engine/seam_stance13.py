"""Refine stance only around a running junction. Keep vertical control
from the source unless the contact band is actually below deck.
"""
from seam_time13 import *
from scipy.linalg import solveh_banded

def horizontal_shift(points,h,level,slope=.018,stick=.81,penalty=88.,strong=.006):
    # One tridiagonal system with a second-order term, in metres/second.
    # Each pair of frames may have a different contact point as the foot
    # rolls forward. Use the same point over an interval to avoid locking
    # its centre instead of the ground patch.
    count=len(points)
    motion=np.diff(points,axis=0)*h
    y=.5*(points[:-1,:,1]+points[1:,:,1])-level
    low=np.min(y,axis=1)
    gap=y-low[:,None]
    contribution=np.exp(-gap/.0023)*np.exp(-np.abs(motion[:,:,1])*.416)
    contribution/=np.maximum(contribution.sum(1,keepdims=True),.0001)
    rate=np.sum(motion*contribution[:,:,None],axis=1)
    # Follow a stable part of the heel or toe. Do not suppress the velocity
    # of a foot actually being placed or lifted off on the edge of a step.
    firm=(1.-smoother(low,strong,.017))*(1.-.929*smoother(length(flat(rate)),.601,1.78))
    weight=firm*stick
    # argmin || d g + d x ||_W^2 + penalty ||x||^2 +
    #        .0117 || d x ||^2 + slope^2 || d2 x ||^2
    B=np.zeros((3,count))
    B[0]=penalty
    B[0,:-1]+=h*h*(weight+.0117)
    B[0,1:]+=h*h*(weight+.0117)
    B[1,:-1]-=h*h*(weight+.0117)
    D=slope*slope*(h**4)
    B[0,:-2]+=D
    B[0,1:-1]+=4.*D
    B[0,2:]+=D
    B[1,:-2]-=2.*D
    B[1,1:-1]-=2.*D
    B[2,:-2]+=D
    rhs=np.zeros((count,2));err=h*weight[:,None]*flat(rate)
    rhs[:-1]+=err;rhs[1:]-=err
    solution=solveh_banded(B,rhs,lower=True,check_finite=False)
    return solution,firm

def footing(x,h,floor,window,active=.86,config=None):
    p,r=fk(x,False)
    offsets=[];pressure=[]
    for k in (71,85):
        sole=ground(p,r,k)
        solution,w=horizontal_shift(sole,h,floor,**(config or {}))
        solution=.037*np.tanh(solution/.037)
        under=np.maximum(.0,floor+.00145-sole[:,:,1].min(axis=1))
        offset=V(solution[:,0],envelope(under,h*.031,.00019),solution[:,1])
        offsets.append(offset*(active*window)[:,None])
        pressure.append(w)
    v,lower=nudge_shin(x,x[:,:3],*offsets,h,window)
    return v,NS(pressure=pressure,delta=offsets,lower=lower)

def adjust_stance(x,a,active=.86,config=None):
    q=x.copy()
    for i,w in enumerate(a.windows):
        A,B=a.routes[i:i+2]
        on=A.start/a.hz+A.actor.end
        off=B.start/a.hz+B.actor.begin
        lo=max(on+.072,w.joint/a.hz-.694)
        hi=min(off-.07,w.joint/a.hz+.694)
        assert hi-lo>.58
        start=max(0,int(np.floor(lo*a.hz))-1)
        end=min(len(x),int(np.ceil(hi*a.hz))+2)
        t=a.t[start:end]
        mask=smoother(t,lo,lo+.246)*(1.-smoother(t,hi-.217,hi))
        q[start:end],w.pressure=footing(q[start:end],a.hz,w.level,mask,active,config)
    a.root=q[:,:3]
    return fixq(q),a
def flowing(plan,limit=.182,shape=.456,rhythm=.76,active=.86,config=None):
    x,a=directed(plan,limit,shape,rhythm)
    return adjust_stance(x,a,active,config)
