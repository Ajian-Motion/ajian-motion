"""Balance S10 stride change between the stance and the leg in the air.
This revision keeps the original spacing experiment reproducible.
"""
from flex_link13 import *

def transition(x,h,t,on,off,goal,limit,exit_margin,shape,mode,floor):
    tight=.0
    if mode=='adaptive':
        # A short link with mandated take-off legs sometimes has one
        # additional stance. Distribute its displacement over the whole
        # open part of the runway, leaving the flight endpoints intact.
        probe=stretch_map(x,h,t,on,off,goal,.74,.144,exit_margin)
        tight=float(smoother(abs(probe.scale),.153,.249))
        mode='loaded'
    leave=.144-.091*tight
    exit_margin-=.103*tight
    sm=stretch_map(x,h,t,on,off,goal,limit,leave,exit_margin)
    sm.tight=tight
    root=x[:,:3]
    p,r=fk(x,False)
    offsets=[]
    w=smoother(t,on+.024,on+.224)*(1.-smoother(t,off-exit_margin-.006,off-.031))
    for ankle in (71,85):
        # A rolling foot has a stable forefoot until toe release. Follow
        # its supporting part while leaving the free heel light.
        sole=ground(p,r,ankle)
        rise=sole[:,0,1]-sole[:,2,1]
        center=mix(sole[:,0],sole[:,2],smoother(rise,-.018,.042)[:,None])
        delta=sm.foot(center)-sm.offset
        # Bounded correction for the swing, full shift at the stance.
        vel=length(flat(np.gradient(smooth(center,.025*h),axis=0)))*h
        weight=(1.-(.832*(1.-shape)+.288*shape)*ease(vel,1.3,6.8))
        correction=delta*(weight*w)[:,None]
        relative=p[ankle]-p[ankle-2]
        clearance=sole[:,:,1].min(1)-floor
        free=smoother(clearance,.004,.071)
        if mode=='radial':
            # A swing leg can be redirected in the air without changing
            # the knee extension. Preserve the swing arc and the pole.
            cand=relative+correction
            arc=unit(cand)*length(relative)[:,None]-relative
            correction=mix(correction,arc,free[:,None])
        elif mode=='loaded':
            # At full reach the legs may briefly be straight. Decouple a
            # lengthened shin from the root height in the unloaded phase.
            limit0=length(L[ankle-1])+length(L[ankle])-.004
            stretch=length(relative+correction)-limit0
            gate=smoother(stretch,-.043,.013)
            match=smoother(clearance,.003,.053)
            response=1.-match*(.752+.248*gate)
            response=smooth(response,.024*h)
            correction*=response[:,None]
        elif mode=='ground':
            correction*=(1.-free)[:,None]
        elif mode!='base':
            raise ValueError('unknown stance policy')
        offsets.append(correction)
    z,pay=nudge_shin(x,root+sm.offset,*offsets,h,w)
    sm.lower=float(pay.max())
    return z,sm

def section(a,i):
    A,B=a.routes[i:i+2]
    on=A.start/a.hz+A.actor.end
    off=B.start/a.hz+B.actor.begin
    active=np.where((a.t>on-.264)&(a.t<off+.264))[0]
    return int(active[0]),int(active[-1]+1),on,off
def regulate(x,a,limit=.182,shape=.456,mode="radial"):
    # Displacements are accumulated once, and are rigid on both sides of
    # a running link, including all obstacle contacts.
    delta=np.zeros(3)
    y=x.copy()
    measurements=[]
    last=0
    for i,w in enumerate(a.windows):
        left,right,on,off=section(a,i)
        # The margins can overlap a neighbouring airborne interval by a
        # few samples. Only its rigid offset may change there.
        # Keep the left measurement margin too. Truncating the samples
        # used by the smoothed distance estimate after a short descent
        # biases the measured speed, even if we keep the flight rigid.
        emit=max(last,left)
        assert emit/a.hz<=on+.005
        window=a.routes[i+1]
        margin=.361 if window.actor.kind=='Shelter'else .171
        span=slice(left,right)
        body,method=transition(x[span],a.hz,a.t[span],on,off,w.link.goal,limit,margin,shape,mode,w.level)
        # Very short drops may finish before the right smoothing pad
        # does. Keep the sampled margin for derivatives but never claim
        # ownership of the next landing when emitting this edit.
        stop=min(right,window.start+int(np.floor(window.actor.end*a.hz+1.e-7)))
        if stop/a.hz<off:raise ValueError('insufficient exit interval')
        y[last:emit,:3]+=delta
        y[emit:stop]=body[emit-left:stop-left]
        y[emit:stop,:3]+=delta
        delta+=method.amount
        window.loc=window.loc+delta
        window.x[:,:3]+=delta
        measurements.append(method)
        last=stop
    y[last:,:3]+=delta
    a.fit=measurements
    a.root=y[:,:3]
    return fixq(y),a

def correct_space(plan,limit=.182,mode="radial",shape=.456,rhythm=.76):
    x,a=synthesize(plan)
    x,a=regulate(x,a,limit,shape,mode)
    return retime(x,a,rhythm)
