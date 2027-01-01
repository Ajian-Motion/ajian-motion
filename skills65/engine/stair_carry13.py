"""Upper-body response to the generated step schedule.

No attempt to reproduce an individual performance. Keep every root and
lower-body channel, including the length of the two exit steps, bit-for-bit.
The first and final flat strides remain the original input whenever the
response is zero. A simple amplitude control is available for ablation.
"""
from flight_profile13 import *
from stair_link13 import add_response
from dataclasses import dataclass
from types import SimpleNamespace as NS
from scipy.interpolate import PchipInterpolator
from body12 import ray
from feet12 import bend_chain
@dataclass
class CarryResponse:
    up:float=.212
    down:float=.966
    transfer:float=.78
    source:float=.886
    elbow:float=.359
    trunk:float=.921
    palm:float=.42
    hand:float=.681
    amplitude:float=.537
    swing:float=1.
    shift:float=.027
    # At a walking cadence leave most of the existing pendulum movement intact.
    strolling:float=.16
def interval(g,start,end,theta,delta=.0,mirror=1.,pre='flat',post='flat'):
    mask=(g['k']>=start)&(g['k']<=end)
    ticks=g['times'][mask]+delta
    foot=g['foot'][mask]*mirror
    widths=g['wide'][mask][1:]
    rise=np.diff(g['y'][mask])
    assert np.all(foot[:-1]==-foot[1:])and np.all(np.diff(ticks)>0)
    return NS(ticks=ticks,step=widths,rise=rise,heading=theta,first=int(foot[0]),pre=pre,post=post,
        run=float(g['run']),duration=float(np.median(np.diff(ticks))),down=bool(rise.sum()<0.))
def plans(a):
    if hasattr(a,'a')and hasattr(a,'b')and hasattr(a,'absolute'):
        q=a.cfg
        n=(q.highest+q.stride-1)//q.stride
        m=-1. if q.turn=='left'else 1.
        return [interval(a.a.sp,0,n,0.,mirror=m,post='turn'),
                interval(a.b.sp,q.extra+1,a.b.sp['n'],m*PI,delta=a.finish-a.b.at,mirror=m,pre='turn',post='accelerate')]
    g=a.schedule
    if 'landing'in g:
        return [interval(g,0,g['top'],.0,post='platform'),
                interval(g,g['landing'],g['n'],g['head'][-1],pre='platform',post='accelerate')]
    return [interval(g,0,g['n'],.0)]
def envelopes(t,info):
    dt=info.duration;first=info.ticks[0];last=info.ticks[-1]
    if info.pre=='turn':
        enter=smoother(t,first-.022,first+1.487*dt)
    elif info.pre=='platform':
        enter=smoother(t,first-2.046*dt,first+.91*dt)
    else:
        enter=smoother(t,first-1.92*dt,first+.924*dt)
    if info.post=='turn':
        tail=1.-smoother(t,last-.469,last-.092)
    elif info.post=='accelerate':
        tail=1.-smoother(t,last+.05*dt,last+3.48*dt)
    elif info.post=='platform':
        tail=1.-smoother(t,last-.559*dt,last+1.475*dt)
    else:
        tail=1.-smoother(t,last-.016*dt,last+1.899*dt)
    return enter*tail
def limb_weights(t,info,c,net):
    dt=info.duration;st=info.ticks
    axis=np.arange(len(st),dtype=float)+(1 if info.first<0 else 0)
    window=PchipInterpolator(st,axis)
    at=np.clip(t+c.shift,st[0],st[-1])
    clock=window(at)+(t+c.shift-at)/dt
    d=float(np.median(info.step));r=float(np.median(info.rise))
    ft=terms(d,r,dt,info.run,c.source)
    params,extent=coefficients(ft,net)
    params=ranges(np.arange(-1.,1.,1/32),params,extent)
    params[1:,:]*=c.swing
    return {1:waves(clock)@params,-1:waves(clock+1.)@params}
def softened(v,h,dt,ratio):
    return mix(smooth(v,max(.18,dt*.862)*h),v,ratio)
def rotate_chain(p,raw,new,facing,desired,weight,c,info,h,static):
    chest=atan_h(p[33]-p[7])
    h0=ry(facing);fw=tr(h0)
    lean=mv(fw,p[3]-p[1]);L0=mv(fw,p[33]-p[7])
    side=np.arctan2(lean[:,0],lean[:,1])
    roll=np.arcsin(np.clip(unit(L0)[:,1],-1.,1.))
    yaw0=wrap(chest-facing)
    if static:
        adj=np.broadcast_to(ID,raw[1].shape)
    else:
        pr=desired[1]
        # Angular momentum is shared by the rib cage and the clavicles.
        # Gaze retains its lead; the arms are a consequence, not a second loop.
        deltaYaw=wrap(pr[:,0]-yaw0)
        sideDelta=(pr[:,2]-side)*.421
        rollDelta=pr[:,1]-roll
        angular=V(0.,.188*np.tanh(deltaYaw/.188),.094*np.tanh((.669*rollDelta-sideDelta)/.094))
        adj0=smooth(angular*weight[:,None]*c.trunk,h*.022)
        def rotate(amount):
            return h0@expv(adj0*amount)@fw
        adj=rotate(1.)
        new[2]=rotate(.597)@raw[2]
        new[3]=adj@raw[3]
        new[4]=rotate(.58)@raw[4]
        new[5]=rotate(.257)@raw[5]
    relspine=mv(raw[1],L[2])+mv(new[2],L[3])
    for s,j in ((-1,7),(1,33)):
        upper=p[j+1]-p[j];fore=p[j+2]-p[j+1]
        new[j-1]=adj@raw[j-1]
        shoulder=relspine+mv(new[3],L[j-1])+mv(new[j-1],L[j])
        U=length(L[j+1]);F=length(L[j+2])
        av=unit(mv(fw,upper));bv=unit(mv(fw,fore))
        hi=wrap(pitch(av)+.53)-.53
        lo=wrap(pitch(bv)-.95)+.95
        if static:
            # Deliberately no learned timing, only scale swing about a slow-moving mean.
            high=mix(hi,softened(hi,h,info.duration,c.amplitude),weight)
            low=mix(lo,softened(lo,h,info.duration,c.amplitude),weight)
            newa=mv(h0,ray(high,av[:,0]))
            newb=mv(h0,ray(low,bv[:,0]))
        else:
            pr=desired[s][:,len(TORSO):]
            # Preserve the small offsets the gait solver placed in the original pose.
            residual=.14*(1.-.38*info.run)
            high=pr[:,0]+residual*(hi-smooth(hi,.17*h))
            low=pr[:,1]+residual*(lo-smooth(lo,.185*h))
            out=pr[:,2]+.21*(s*av[:,0]-smooth(s*av[:,0],.167*h))
            facing_lo=pr[:,3]+.19*(s*bv[:,0]-smooth(s*bv[:,0],.162*h))
            high=np.clip(high,-1.51,.973);low=np.clip(low,-.332,2.377)
            shapeU=ray(high,s*np.clip(out,.006,.581))
            shapeF=ray(low,s*np.clip(facing_lo,-.57,.524))
            move=shapeU*U+shapeF*F
            hand=LEG*V(s*pr[:,6],pr[:,7],pr[:,5])-mv(fw,shoulder)
            err=hand-move
            move+=unit(err)*(.084*np.tanh(length(err)/.084)*c.hand)[:,None]
            # Pull the elbow toward its conditional flexion before solving the wrist.
            depth=np.sqrt(U*U+F*F+2*U*F*np.cos(np.clip(pr[:,4],.26,2.167)))
            move=unit(move)*mix(length(move),depth,c.elbow)[:,None]
            y=mv(fw,shoulder)+move
            # Prevent the palm crossing through the waist during the return.
            near=1.-smoother(abs(y[:,2]),.076,.213)
            floor=.115+.061*near
            correction=.006*np.logaddexp(0.,(floor-s*y[:,0])/.006)
            move[:,0]+=s*smooth(correction,.026*h)
            # Keep the existing elbow plane in regions where the mean is nearly straight.
            anchor=unit(.832*shapeU+.168*av)
            hu,wu=bend_chain(np.zeros_like(move),move,anchor,U,F)
            hv=unit(mv(h0,hu));wv=unit(mv(h0,wu-hu))
            newa=unit(mix(upper/U,hv,weight[:,None]))
            newb=unit(mix(fore/F,wv,weight[:,None]))
        up=align(upper,newa);down=align(fore,newb)
        new[j]=up@raw[j]
        new[j+1]=down@raw[j+1]
        palm=down
        if not static and c.palm:
            fingers=p[j+6]+p[j+9]-2*p[j+2]
            before=mv(down,fingers)
            toward=mv(h0,ray(pr[:,8],np.clip(pr[:,9],-.621,.621)*s))
            v=rotvec(align(before,toward))
            delta=unit(v)*(.325*np.tanh(length(v)/.325)*c.palm*weight)[:,None]
            palm=expv(smooth(delta,.023*h))@palm
        for finger in range(j+2,j+18):
            if finger in raw:new[finger]=palm@raw[finger]
def restrict(x,r,w):
    y=from_world(x[:,:3],r)
    keys=[2,3,4,5,6,7,8,9,32,33,34,35]
    out=x.copy()
    # Finger articulation belongs to the base controller. The palm orientation
    # carries the fingers. Exclude all changes to leg and pelvis quaternions.
    active=w>1e-8
    for j in keys:
        first=3+index[j]*4
        a=y[:,first:first+4]
        a[dot(a,x[:,first:first+4])<0]*=-1.
        out[active,first:first+4]=a[active]
    return out
def apply_response(x,a,version='model',*,net=None,settings=None):
    if version=='original':return x.copy()
    if version not in ['static','model']:raise ValueError('Unknown arm policy')
    c=settings or CarryResponse()
    plan=plans(a)
    static=version=='static'
    h=a.hz if hasattr(a,'absolute')else a.p.hz
    t=np.arange(len(x))/h
    out=x.copy()
    for info in plan:
        amount=1. if static else (c.down if info.down else c.up)
        if not static and info.down:
            amount*=1.-(1.-c.strolling)*float(smoother(info.duration,.275,.445))
        if not info.down and static:continue
        gate=envelopes(t,info)*amount
        if np.max(gate)<.001:continue
        actors,r=fk(out)
        clean=dict(r)
        heading=t*0.+info.heading
        if hasattr(a,'heading') and hasattr(a,'window'):
            yawtrack=np.unwrap(a.heading[a.window])
            heading+=.92*wrap(yawtrack-heading)
        pred=None if static else limb_weights(t,info,c,net)
        if not static:
            pred=add_response(actors,r,info,pred,t,heading,c,learned()if net is None else net)
        rotate_chain(actors,r,clean,heading,pred,gate,c,info,h,static)
        out=restrict(out,clean,gate)
    assert np.array_equal(out[:,:7],x[:,:7]) and np.array_equal(out[:,3+4*index[69]:],x[:,3+4*index[69]:])
    if not np.isfinite(out).all():raise ValueError('Non-finite upper response')
    return out
