"""Retain a horizontal delivery goal while steering around a fixed corner.
All trajectory fields are analytic. No sample ID or frame sequence is an input.
"""
import numpy as np
from dataclasses import replace
from scipy.interpolate import PchipInterpolator
from kin12 import RAD,ry,flat
from corner_carry13 import fixture,scan,clearance
def end_xz(a):
    if a.put:return flat(a.stations[-1].anchor)
    if a.give:return flat(a.itemCenter[int(round(a.u*a.hz))])
    return flat(a.root[-1])
def forward(theta):return np.stack([np.sin(theta),np.cos(theta)],axis=-1)
def sequence(a,n=144):
    f=np.linspace(.0,1.,n+1)
    mid=.5*(f[:-1]+f[1:])
    cur=PchipInterpolator([.0,.164,.491,.853,1.],[.0,.024,.513,.966,1.])
    theta=cur(mid)*a.p.turn*RAD+a.depart
    # Estimate nominal arc length from the cruise, independently of postural bob.
    size=a.p.speed/max(.001,np.quantile(np.gradient(a.fraction,a.t),.95))
    d=forward(theta)*size/n
    center=np.vstack([np.zeros((1,2)),np.cumsum(d,axis=0)])
    idx=np.minimum(len(a.t)-1,np.searchsorted(a.fraction,mid))
    root=flat(a.root[idx]);grip=flat(a.itemCenter[idx])-root
    return f,theta,size,d,center,root,grip
def fields(a,table,margin,extra=None):
    f,theta,size,d,center,root,grip=sequence(a)
    p=a.p
    # The offset and its derivative vanish at both ends. The foot clock
    # is later spread over the new arc length. This lets the turn take
    # a little longer instead of moving the bench when a table is closer.
    safe=.038+.49*np.hypot(p.width,p.depth)
    bound=np.minimum(clearance(root,table)-.234,clearance(root+grip,table)-safe)
    pivot=f[np.argmin(bound)]
    place=float(np.clip(.545*pivot+.455*.5,.345,.655))
    deficit=float(max(.0,margin-bound.min()))
    levels=np.array([(skew,aim,boost)for aim in (0.,-.19,.19,-.372,.372)
            for skew in (0.,-.079,.079) for boost in (.014,.047,.081,.137,.221,.349)])
    skew,aim,boost=levels.T
    amplitude=deficit+boost
    middle=np.clip(place+skew,.296,.703)
    # Quadratic end slope, cubic peak. Different timing on either side of
    # the peak lets the load round a corner already approaching the turn.
    xi=np.minimum(f[None,:]/middle[:,None],(1.-f)[None,:]/(1.-middle[:,None]))
    basis=xi**2*(3.-2.*xi)
    turn=a.depart+np.interp(place,f[1:],theta-a.depart)
    direction=forward(turn-np.sign(p.turn)*np.pi*.5+aim)
    displacement=basis[:,:,None]*(amplitude[:,None]*direction)[:,None,:]
    if extra is not None:
        displacement+=(f*f*(3.-2.*f))[None,:,None]*np.array(extra).reshape(1,1,2)
    travel=d+np.diff(displacement,axis=1)
    roll=np.linalg.norm(travel,axis=-1)
    length=roll.sum(axis=1)
    uh=np.unwrap(np.arctan2(travel[:,:,0],travel[:,:,1]),axis=1)
    uh+=2.*np.pi*np.round((a.depart-uh[:,:1])/(2.*np.pi))
    relative=uh-theta
    yy=np.sin(relative);xx=np.cos(relative)
    newbody=root+.5*(displacement[:,1:]+displacement[:,:-1])
    newitem=newbody+np.stack([xx*grip[:,0]+yy*grip[:,1],-yy*grip[:,0]+xx*grip[:,1]],axis=2)
    g=np.minimum(clearance(newbody,table)-.234,clearance(newitem,table)-safe).min(axis=1)
    # Angular acceleration uses the new distance parameter. Avoid sharp
    # late course changes even when they would shorten the route slightly.
    dyaw=np.diff(uh,axis=1)/(.5*(roll[:,1:]+roll[:,:-1]))*p.speed/RAD
    edge=np.max(abs(dyaw),axis=1)
    allturn=np.sum(abs(np.diff(uh,axis=1)),axis=1)/RAD
    clock=(length-size)/p.speed
    overshoot=np.maximum(.0,allturn-abs(p.turn)-6.)
    cost=.0039*np.maximum(.0,edge-89.)+np.maximum(clock,.0)*.46+.44*amplitude+.0032*overshoot
    cost+=13.*np.maximum(.0,margin+.019-g)
    cost+=.112*abs(aim)+.31*abs(skew)
    ok=(edge<=161.)&(clock<2.721)&(np.max(abs(uh-a.depart),axis=1)<147.*RAD)
    candidates=np.flatnonzero(ok)
    for k in candidates[np.argsort(cost[ok])]:
        value=(uh[k]-a.depart)/RAD
        u=(np.cumsum(roll[k])-.5*roll[k])/length[k]
        samples=np.linspace(0.,1.,16)
        knots=np.interp(samples,u,value)
        knots[0]=.0;knots[-1]=p.turn
        moves=tuple((float(j),float(y))for j,y in zip(samples,knots))
        yield replace(p,turn=0.,travel=p.travel+clock[k],bends=moves,departure=a.depart/RAD,
           lead='left' if a.left==-1 else'right'),float(g[k]),float(edge[k]),int(k)
def close_curve(a,f,margin,extra,seed=None):
    """Refine a tight corner when the exit is close to the far edge.
    Minimize changes in heading and in turn speed subject to both the
    space needed for the load and the requested endpoint.
    """
    from scipy.optimize import least_squares
    from scipy.interpolate import CubicSpline
    p=a.p
    steps=84
    progress,theta,size,d,center,root,grip=sequence(a,steps)
    grid=np.linspace(0.,1.,10);xs=(progress[1:]+progress[:-1])*.5
    spline=CubicSpline(grid,np.eye(len(grid)),axis=0,bc_type='clamped')
    mat=spline(xs)
    radius=.038+.49*np.hypot(p.width,p.depth)
    sg=np.sign(p.turn)
    initial=np.interp(grid,xs,theta-a.depart)
    goal=p.turn*RAD
    at=np.argmin(clearance(root,f))
    aim=float(np.clip(xs[at],.296,.755))
    above=margin+.016
    def penalty(par,returning=False):
        ang=np.r_[0.,par[:-1],goal]
        length=size+par[-1]
        yaw=mat@ang
        rate=(np.diff(yaw)*steps*p.speed/length)
        move=forward(yaw+a.depart)*length/steps
        shift=np.cumsum(move-d,axis=0)
        actual=root+shift-.5*(move-d)
        err=yaw+a.depart-theta
        dx=np.cos(err)*grip[:,0]+np.sin(err)*grip[:,1]
        dz=-np.sin(err)*grip[:,0]+np.cos(err)*grip[:,1]
        A=clearance(actual,f)-.234
        B=clearance(actual+np.stack([dx,dz],axis=-1),f)-radius
        if returning:return min(A.min(),B.min()),np.max(abs(rate))/RAD,shift[-1]
        return np.concatenate([.122*err,.175*rate,2.63*np.diff(rate),
            .25*(ang[1:-1]-initial[1:-1]),np.array([.58*par[-1]]),
            96.*(shift[-1]-extra),
            56.*np.minimum(.0,A-above),56.*np.minimum(.0,B-above),
            4.*np.maximum(.0,abs(rate)-2.23),17.*np.maximum(.0,abs(yaw)-2.47)])
    if seed is not None and seed.bends:
        vals=np.asarray(seed.bends)
        par=np.r_[np.interp(grid[1:-1],vals[:,0],vals[:,1])*RAD,(seed.travel-p.travel)*p.speed]
    else:
        par=np.r_[initial[1:-1]+sg*.52*np.tanh((grid[1:-1]-aim)*9.),.706]
    mx=np.r_[np.full(8,2.51),2.683*p.speed]
    mn=np.r_[np.full(8,-2.51),-.026]
    fit=least_squares(penalty,np.clip(par,mn+.0001,mx-.0001),bounds=(mn,mx),max_nfev=39,ftol=.00015)
    g,rate,end=penalty(fit.x,True)
    if rate>161. or g<.025:return None
    points=np.linspace(0.,1.,16)
    curve=(spline(points)@np.r_[0.,fit.x[:-1],goal])/RAD
    if np.max(abs(curve))>149.9:return None
    q=replace(p,turn=.0,travel=p.travel+float(fit.x[-1])/p.speed,
        bends=tuple((float(u),float(v))for u,v in zip(points,curve)),departure=a.depart/RAD,
        lead='left'if a.left<0 else'right')
    return q,float(g)
def round_trip(q,make,table,margin=.086,budget=.12,strict=True):
    f=fixture(table)
    if q.bends or abs(q.turn)<43. or abs(q.turn)>124. or q.travel<1.18:raise ValueError('one turn only in this planner')
    if not .0<=margin<=.262 or not .012<=budget<=.196:raise ValueError('invalid gap or goal tolerance')
    x,a=make(q)
    original=end_xz(a)
    before=scan(a,f);best=(.0,x,a,before,0.,before,None)
    def cost(g,d):return d+9.*max(.0,margin-.018-g)
    best=(cost(before,.0),*best[1:])
    attempts=0
    if before<margin-.001:
        # The exact leg solver accounts for which foot closes the last step.
        # Refit only the endpoint residual, leaving the chosen headings intact.
        extra=np.zeros(2)
        for iteration in range(4):
            count=0
            changed=False
            for params,pred,rate,k in fields(a,f,margin,extra=extra):
                if count>1 or (count and pred<margin*.5):break
                body,b=make(params)
                attempts+=1;count+=1
                actual=scan(b,f)
                diff=end_xz(b)-original
                err=float(np.linalg.norm(diff))
                score=cost(actual,err)
                if score<best[0]:
                    best=(score,body,b,actual,err,pred,k)
                    changed=True
                if best[4]<min(.042,budget) and best[3]>margin-.022:break
            if best[4]<min(.042,budget) and best[3]>margin-.022:break
            if not count or (not changed and iteration>1):break
            extra-=np.clip(end_xz(best[2])-original,-.15,.15)*.815
    if best[3]<margin-.025 or best[4]>budget:
        extra=np.zeros(2)
        trial=best[2].p
        for _ in range(3):
            choice=close_curve(a,f,margin,extra,trial)
            if choice is None:break
            trial,pred=choice
            body,seq=make(trial);attempts+=1
            gap=scan(seq,f)
            drift=end_xz(seq)-original
            err=float(np.linalg.norm(drift))
            if cost(gap,err)<best[0]:best=(cost(gap,err),body,seq,gap,err,pred,-1)
            if gap>=margin-.032 and err<min(.044,budget):break
            extra-=.89*drift
    _,x,b,after,diff,pred,k=best
    if strict and (after<max(.0,margin-.05) or diff>budget):raise ValueError('no path reaches the requested goal within the clearance budget')
    b.desk=dict(center=[float(f.c[0]),.0,float(f.c[1])],angle=f.y,width=f.w,depth=f.d,height=f.h,
          gap=after,raw=before,approx=pred,attempts=attempts,goal=original.tolist(),error=diff,delta=b.p.travel-a.p.travel)
    if b is not a:
        b.events=[e for e in b.events if e[0]!='换向']
        b.events.append(['绕过桌角',float(b.mid)])
        b.events.sort(key=lambda v:v[1])
    return x,b
