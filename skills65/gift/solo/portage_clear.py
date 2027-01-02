"""World-space footprints and knee clearance. Keep side crossover steps.
Footprints may change in the planning pass. Every stance is fixed in world.
"""
import numpy as np
from scipy.ndimage import maximum_filter1d
from am import feet12,EX,EY,EZ,HZ,RAD,L,LEG,unit,align,cross,angle,length,dot,tr,mv,V,flat,ry,smoother,smooth,blend
from pressure_anchor import adapt_step
def blend_corners(q,edge=.164):
    gap=np.minimum(q,1.-q)
    ratio=np.clip(gap/edge,0.,1.)
    effect=gap*(1-ratio)**3*(1+2*ratio)
    return np.clip(q+np.sign(q-.5)*effect,.0,1.)
def rocker_lift(q,raw,control):
    t=4*q*(1-q)
    natural=.053*t*t/(t+.209)
    floor=natural+.0017*np.logaddexp(0.,(raw-natural)/.0017)-.0017*np.log(2.)*np.exp(-t/.025)
    return raw+control*(floor-raw)
def start_yaw(mid,clock,heading,heading_time,func):
    return func(heading+mid,clock,heading_time)
def members(w):
    j=np.asarray(w['event']-w['event'].min(),int)
    n=int(j.max())+2;t=w['travel']
    return j,n,t
def add(step,change):
    step['ank']+=change;step['center']+=change
    step['adjustment']=step.get('adjustment',.0)+change
def widen(feet,axis,gate,width,steps=5):
    # A sparse, shared pair of basis weights per frame, linear in clip duration.
    ls=[members(q)for q in feet]
    initial=dot(feet[1]['ank']-feet[0]['ank'],axis)
    if np.max((width-initial)*gate)<.001:return
    changes=[np.zeros((n,3))for j,n,t in ls]
    def warp(q,x):
        k,n,t=q
        return (1.-t[:,None])*x[k]+t[:,None]*x[k+1]
    for _ in range(steps):
        cur=initial+dot(axis,warp(ls[1],changes[1])-warp(ls[0],changes[0]))
        slack=np.clip(gate,0.,1.)*np.clip(width-cur,0.,.152)
        if slack.max()<.001:break
        w=slack**1.88
        for s,(j,n,t),buf in zip((-1.,1.),ls,changes):
            def distribute(v):
                return np.bincount(j,weights=(1.-t)*v,minlength=n)+np.bincount(j+1,weights=t*v,minlength=n)
            val=np.column_stack([distribute(z*w*slack)for z in axis.T])
            buf+=(.456*s)*val/(distribute(w)[:,None]+.000032)
            buf*=np.minimum(1.,.092/np.maximum(.001,length(buf)))[:,None]
    for foot,projection,buf in zip(feet,ls,changes):add(foot,warp(projection,buf))
def supports(u,a,feet,strength):
    normal=unit(cross(EY,u.v))
    # Decide the lane from the model before the projection. A lead foot can
    # pass on either side of the trailing foot when coming out of a turn.
    state=u.state
    predicted=LEG*mv(u.B,state.ankle[:,1]-state.ankle[:,0])
    estimate=dot(normal,predicted)
    side=smooth(estimate,.123*HZ)
    chosen=np.where(side>=.0,1.,-1.)
    if not u.c.order:u.clear_normal=normal*chosen[:,None]
    # A segment through a switch of crossover sign cannot exchange its two
    # planted feet. Orient the swing first; correct a planted trajectory slowly.
    start=feet[1]['ank']-feet[0]['ank']
    along=dot(start,unit(u.v))
    active=smoother(np.abs(side),.004,.068)
    gate=(1.-smoother(abs(along),.312,.548))*active*strength
    width=np.clip(.144+.27*abs(side),.157,.238)
    if u.c.order:
        gate=(1.-smoother(abs(along),.254,.473))*strength
        width=u.spacing+.018*u.ambiguity
    for j,f in zip((69,83),feet):
        adjust=adapt_step(a,j,f['ank'],f['event'],f['travel'],clearance=.019,minimum=.19*f['bend'],max_correction=.137,steps=10)
        add(f,adjust)
    widen(feet,u.clear_normal,gate,width,steps=8)
    gap=dot(feet[1]['ank']-feet[0]['ank'],u.clear_normal)
    residual=gate*np.clip(width+.009-gap,0.,.136)
    for f in feet:
        lift=np.sin(np.pi*f['q'])**2
        bow=(u.clear_normal*residual[:,None])
        add(f,smooth(bow,.058*HZ)*(lift*.782*f['s'])[:,None])
def envelope(signal,sigma=.038,curvature=4.9):
    # A lower bound on the required correction is enforced for all frames.
    # At a local peak allow the previous and next samples to share the load.
    k=int(np.ceil(4.*sigma*HZ));z=np.pad(signal,k,mode='edge')
    band=np.lib.stride_tricks.sliding_window_view(z,2*k+1)
    cost=curvature*(np.arange(-k,k+1)/HZ)**2
    expansion=np.max(band-cost[None,:],axis=1)
    m=smooth(expansion,sigma*HZ)+curvature*sigma**2
    return np.maximum(m,signal)
def root_limit(a,u,feet):
    top=[];desired=[];weights=[]
    for j,f in zip((69,83),feet):
        A,B=length(L[j+1]),length(L[j+2])
        d=f['ank']-a.root-mv(a.r[1],L[j])
        d2=dot(d,d)-d[:,1]**2
        bound=A+B-.00232
        top.append(d[:,1]+np.sqrt(np.maximum(.01,bound*bound-d2)))
        soft=A*A+B*B+2*A*B*np.cos(np.clip(f['bend'],.112,1.39))
        desired.append(d[:,1]+np.sqrt(np.maximum(.01,soft-d2)))
        weights.append(.042+np.exp(-f['lift']/.022))
    tar=feet12.smoother_min(np.stack(top),.0053)
    weighted=sum(v*w for v,w in zip(desired,weights))/sum(weights)
    reg=.319*np.clip(smooth(weighted,.077*HZ),-.088,.056)
    demand=reg-tar
    limit=envelope(demand)
    adjust=.0036*np.logaddexp(0.,limit/.0036)
    a.root[:,1]+=reg-adjust
    return tar
def knees(u,a,feet):
    # Use the estimated joint configuration as a bend plane, allowing the
    # new ankle position to change the angle of flexion.
    for i,(j,f)in enumerate(zip((69,83),feet)):
        v=unit(mv(u.B,u.state.thigh[:,i]))
        w=unit(mv(u.B,u.state.calf[:,i]))
        axis=unit(f['ank']-a.root-mv(a.r[1],L[j]))
        bend=mv(align(unit(v+w),axis),v-w)
        pole=mv(ry(u.h+f['pole']),EZ)
        if u.c.order:
            bend=mv(ry(u.adjust),bend)
            prior=unit(bend+.456*pole)
        else:prior=unit(bend+.323*pole)
        f['custom_pole']=unit(smooth(prior,.032*HZ))
def distance_guard(u,a,feet):
    # Soft knee-space correction, separate from whether the feet cross in view.
    c=[];upper=[]
    for j,f in zip((69,83),feet):
        hip=a.root+mv(a.r[1],L[j])
        joint=hip+mv(a.r[j],L[j+1])
        axis=unit(f['achieved']-hip)
        pivot=hip+dot(axis,joint-hip)[:,None]*axis
        c.append((pivot,joint-pivot));upper.append(hip)
    gap=c[1][0]+c[1][1]-c[0][0]-c[0][1]
    mx=length(gap)
    if np.min(mx)>.131:return False
    right=unit(upper[1]-upper[0])
    lane=u.clear_normal
    # Keep spacing compatible with the direction of the pelvis even on a crossover.
    orient=unit(smooth(lane,.082*HZ)+.555*right)
    extra=np.sqrt(np.maximum(.0,.137**2-(dot(gap,gap)-dot(gap,orient)**2)))-dot(gap,orient)
    space=length(c[0][1])+length(c[1][1])
    ratio=np.clip(extra/np.maximum(.078,space),0.,.51)
    ratio*=1.-smoother(mx,.088,.142)
    signal=smooth(maximum_filter1d(ratio,11,mode='nearest'),.052*HZ)
    for (_,delta),f in zip(c,feet):
        f['custom_pole']=unit(delta)+orient*(signal*1.51*f['s'])[:,None]
    return True
