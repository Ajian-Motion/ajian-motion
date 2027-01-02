"""Route, stop/start, carry endpoints and support-aware composition at 60 Hz."""
from dataclasses import dataclass,field
import numpy as np
from scipy.interpolate import CubicSpline,PchipInterpolator
from scipy.spatial.distance import cdist
from am import (Body,generate,clock,fixq,retime,placed,HZ,L,ID,EX,EY,EZ,
                V,RAD,PI,yaw,flat,quat,mat,length,fk,ry,tr,mv,smoother,
                smooth,unit,dot,ground,rotvec,blend,ease,act)
from control import Actor,Record

def plan_curve(points,*,initial=None,final=None,precision=.02):
    """Fit an arc-length planar path through (x,z) positions. Supports end tangents in degrees."""
    points=np.asarray(points,dtype=float)
    if points.ndim!=2 or points.shape[1]!=2 or len(points)<2 or not np.isfinite(points).all():
        raise ValueError('need two or more [x,z] positions')
    chords=length(np.diff(points,axis=0))
    if min(chords)<.05 or precision<=0:raise ValueError('remove duplicate or very close waypoints')
    knots=np.r_[0,np.cumsum(chords)]
    def boundary(deg):
        return 'natural' if deg is None else (1,np.array([np.sin(RAD*deg),np.cos(RAD*deg)]))
    path=CubicSpline(knots,points,bc_type=(boundary(initial),boundary(final)),axis=0)
    u=np.unique(np.r_[np.linspace(0,knots[-1],max(8,int(knots[-1]/precision)+1)),knots])
    p=path(u);v=path(u,1)
    if length(v).min()<.045:raise ValueError('cusp in path, use a separate pivot for a reversal')
    dist=np.r_[0.,np.cumsum(length(np.diff(p,axis=0)))]
    bearing=np.unwrap(np.arctan2(v[:,0],v[:,1]))
    return Record(points=p,length=float(dist[-1]),s=dist,bearing=bearing/RAD,
                  turns=np.gradient(bearing,dist),events=np.interp(knots,u,dist),
                  coord=CubicSpline(dist,p,axis=0))

def journey(points,*,speed=1.14,wait=.48,settle=.62,initial=None,final=None,reverse=False,
            offset=0.,gait='walk',seed=251,**opts):
    """A route with natural starts and stops. Returns a clip with timing and path information."""
    xy=np.asarray(points,float)
    if reverse:
        xy=xy[::-1];wait,settle=settle,wait
        initial,final=(None if final is None else final+180),(None if initial is None else initial+180)
    route=plan_curve(xy,initial=initial,final=final)
    if route.length<.28:raise ValueError('short reach: shift support or use a side step')
    indices=np.unique(np.r_[np.arange(0,len(route.s),4),len(route.s)-1])
    bearing=list(zip(route.s[indices]/route.length,route.bearing[indices]))
    x,ctx=generate('travel',True,distance=route.length,speed=speed,gait=gait,seed=seed,bearing_profile=bearing,
                   wait=wait,settle=settle,**opts)
    t=clock((len(x)-1)/HZ)
    s=ctx.s[ctx.window].copy();s=np.clip(s,0.,route.length)
    # Use the same distance clock for both trajectory and footfalls.
    raw=ctx.path[ctx.window].copy()
    p=route.coord(s)
    x[:,[0,2]]+=p-flat(raw)
    x[:,1]+=offset
    theta=np.interp(s,route.s,route.bearing)
    v=ctx.v[ctx.window].copy()
    stamps=np.interp(route.events,s,t)
    if reverse:
        x=fixq(x[::-1].copy());theta=theta[::-1];v=v[::-1];s=route.length-s[::-1];p=p[::-1]
        stamps=t[-1]-stamps[::-1]
    ix=np.flatnonzero(v>.05*max(v))
    markers={'move':float(t[ix[0]]),'settle':float(t[ix[-1]])}
    markers.update({'point'+str(i):float(at) for i,at in enumerate(stamps)if 0<i<len(stamps)-1})
    return Record(body=x,t=t,bearing=theta,axis=V(p[:,0],offset,p[:,1]),speed=v,distance=s,marks=markers)

def pass_path(t,points,*,initial=None,final=None,gait='walk',reverse=False,origin=0.,seed=271,phase=.12,**opts):
    """Continuous gait along timed world positions. Keep moving over the entire window."""
    t=np.asarray(t,float);p=np.asarray(points,float)
    if p.shape==(len(t),2):p=V(p[:,0],origin,p[:,1])
    if p.shape!=(len(t),3) or len(t)<28 or abs(t[0])>1e-6 or not np.allclose(np.diff(t),1/HZ):
        raise ValueError('expected a moving path >= 0.45 seconds, sampled at 60 Hz')
    if reverse:p=p[::-1]
    v=np.gradient(p,t,axis=0)
    speed=length(flat(v))
    if np.min(speed)<.34 or np.max(speed)>{'walk':1.98,'run':4.95,'sprint':7.1,'mix':6.7}[gait]:
        raise ValueError(f'{gait} cannot cover {speed.min():.3g}..{speed.max():.3g} m/s, use journey for starts and stops')
    heading=np.unwrap(yaw(v))/RAD
    indices=np.unique(np.r_[np.arange(0,len(t),4),len(t)-1])
    theta=list(zip(t[indices],heading[indices]))
    steps=list(zip(t[indices],speed[indices]))
    key='walk'if gait=='mix'else gait
    x,ctx=generate(key,True,seconds=float(t[-1]),speed=float(np.mean(speed)),speeds=steps,
                   gait=gait,seed=seed,angles=theta,phase=phase,**opts)
    ax=ctx.path[ctx.window]
    x[:,:3]+=p-ax
    if reverse:x=fixq(x[::-1].copy())
    return x

def _feet(x):
    p,r=fk(x,False)
    foot=np.stack([p[k] for k in (71,72,85,86)],axis=1)
    heel=np.stack([ground(p,r,j)for j in (71,85)],axis=1)
    palms=np.stack([p[k]for k in (9,35)],axis=1)
    return p,r,foot,heel,palms

def _features(x):
    pos,r,foot,markers,wrists=_feet(x)
    c=x[:,:3]; off=foot-c[:,None,:]
    v=np.gradient(foot,axis=0);vroot=smooth(np.gradient(c,axis=0),2.2)
    # Detect bearing and swing in world space, including when the actor walks backwards.
    support=markers[:,:,:,1].min(axis=2)
    support-=np.min(support,axis=1)[:,None]
    w=(1.-ease(support,.015,.135))*(1.-ease(length(flat(v[:,[0,2]]))*HZ,.28,2.3))
    arms=(wrists-c[:,None,:])*.27
    knees=np.stack([pos[k]-c for k in (70,84)],axis=1)
    facing=np.stack([mv(r[k],EZ)for k in (1,3,5)],axis=1)
    return np.column_stack([off.reshape(len(c),-1),v.reshape(len(c),-1)*4.5,arms.reshape(len(c),-1),
        knees.reshape(len(c),-1)*.62,facing.reshape(len(c),-1)*.16,vroot*6.8,w*.093])

def _limits(span,xlen,w,tail,search):
    low=w;hi=xlen-w-1
    if span is None:
        k=int(round(search*HZ))
        if tail:low=max(w,hi-k)
        else:hi=min(xlen-w-1,low+k)
    else:
        low=max(w,int(np.ceil(span[0]*HZ)));hi=min(xlen-w-1,int(np.floor(span[1]*HZ)))
    if hi<low:raise ValueError('no search window for requested blend')
    return np.arange(low,hi+1)

def splice(x,y,i,j,seconds=.245,*,join='flow',level=0.,shift=None,lead=.038):
    """Blend around a centre chosen on each clip. Keep vertical offset explicit.
    For flow joins integrate velocities to avoid an artificial stop halfway.
    For rest joins align the planted feet. For fixed joins honour absolute coordinates.
    """
    x=np.asarray(x,float);y=np.asarray(y,float)
    w=int(round(seconds*HZ));i=int(i);j=int(j)
    if w<3 or i<w or j<w or w+i>=len(x) or w+j>=len(y):
        raise ValueError('not enough frames around both cuts')
    a=x[i-w:i+w+1];b=y[j-w:j+w+1]
    ramp=np.linspace(-1,1,2*w+1);u=smoother((ramp+1)*.5)
    delta=np.zeros(3)
    if join=='flow':
        # Integrating the blended velocity determines a single translation for
        # the remainder, including the first frame after the transition.
        weight=.5*(u[1:]+u[:-1])
        v1=np.diff(a[:,:3],axis=0);v2=np.diff(b[:,:3],axis=0)
        horizontal=a[0,:3]+np.vstack([np.zeros(3),np.cumsum(v1+weight[:,None]*(v2-v1),axis=0)])
        delta=horizontal[-1]-b[-1,:3];delta[1]=level
        root=horizontal.copy()
        root[:,1]=a[:,1]+u*(b[:,1]+level-a[:,1])
    elif join=='rest':
        pa,ra=fk(a,False);pb,rb=fk(b,False)
        for k in (71,85):delta+=.5*(pa[k][w]-pb[k][w])
        delta[1]=level
        root=a[:,:3]+u[:,None]*(b[:,:3]+delta-a[:,:3])
    elif join=='fixed':
        if shift is not None:delta=np.asarray(shift,float)
        root=a[:,:3]+u[:,None]*(b[:,:3]+delta-a[:,:3])
    else:raise ValueError('join must be flow, rest or fixed')
    ra=mat(a[:,3:207].reshape(-1,51,4));rb=mat(b[:,3:207].reshape(-1,51,4))
    timing=np.zeros(51)
    timing[1:5]=np.array([.35,.68,.84,1.])*lead
    timing[[5,6,7,8,24,25,26,27]]=lead*.4
    # Blend the next intention first in chest and neck, without relaxing
    # the support foot ahead of its actual change of phase.
    fraction=(1+ramp[:,None]+(1-ramp[:,None]**2)*(timing*HZ/w))*.5
    q=quat(blend(ra,rb,smoother(fraction))).reshape(len(u),-1)
    m=np.column_stack([root,q])
    rest=y[j+w+1:].copy();rest[:,:3]+=delta
    assembled=fixq(np.concatenate((x[:i-w],m,rest),axis=0))
    return Record(body=assembled,frame=i,cut=(i,j),radius=w,shift=delta,offset=(i-j)/HZ)

def connect(x,y,*,span_a=None,span_b=None,seconds=.245,search=.82,join='flow',level=0.,lead=.038,adapt=True,floor=0.,**kw):
    if min(len(x),len(y))<12:raise ValueError('poses too short')
    w=int(round(seconds*HZ));a=_limits(span_a,len(x),w,True,search);b=_limits(span_b,len(y),w,False,search)
    first=_features(x[max(0,a[0]-w):a[-1]+w+1]);second=_features(y[max(0,b[0]-w):b[-1]+w+1])
    u=a-a[0]+w;v=b-b[0]+w
    cost=cdist(first[u],second[v])
    for k in (-w//2,w//2):
        cost+=.23*cdist(first[u+k],second[v+k])
    # Mild tie-break near the requested boundaries. This does not override a
    # planted/swing mismatch.
    cost+=.014*((a[-1]-a[:,None]+b[None,:]-b[0])/HZ)
    h,k=np.unravel_index(cost.argmin(),cost.shape)
    if join=='flow' and adapt:
        from root_hold import choose_root
        if kw:raise ValueError('unexpected flow settings '+str(list(kw)))
        out=choose_root(x,y,int(a[h]),int(b[k]),seconds,level,lead,floor,'context')
        out.match=float(cost[h,k])
        old=cdist(first[u,:24],second[v,:24])
        r,s=np.unravel_index(old.argmin(),old.shape)
        if (h,k)!=(r,s) and cost[r,s]<max(.96,cost[h,k]*1.52):
            other=choose_root(x,y,int(a[r]),int(b[s]),seconds,level,lead,floor,'phase')
            other.match=float(cost[r,s])
            if other.rank+.32*other.match<out.rank+.32*out.match:out=other
    else:
        out=splice(x,y,int(a[h]),int(b[k]),seconds,join=join,level=level,lead=lead,**kw)
        out.match=float(cost[h,k])
    return out

class Sequence:
    """Accumulate clips and preserve the relationship to the original event clocks."""
    def __init__(self,body,**markers):
        self.body=np.asarray(body,float).copy();self.marks=dict(markers);self.joins=[]
    @property
    def seconds(self):return (len(self.body)-1)/HZ
    @property
    def t(self):return np.arange(len(self.body))/HZ
    def append(self,body,*,markers=None,**opts):
        out=connect(self.body,body,**opts)
        if any(x>out.frame/HZ for x in self.marks.values()):raise ValueError('a previous event would be cropped')
        extra={k:float(t+out.offset)for k,t in (markers or {}).items()}
        if any(t<out.frame/HZ or t>(len(out.body)-1)/HZ for t in extra.values()):raise ValueError('an incoming event would be cropped')
        if set(extra)&set(self.marks):raise ValueError('duplicate event name')
        self.marks.update(extra)
        self.body=out.body
        self.joins.append(dict(frame=out.frame,match=out.match,offset=out.offset,shift=out.shift.tolist(),radius=out.radius))
        return out
