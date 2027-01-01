"""A second, anticipatory control. Reduce recovery in the last two
strides. Torso, eye-line and arms respond to the same support clock."""
from landing12 import *
from kin12 import tr,unit,blend,set_world_parent
@dataclass
class GroundedReturn(QuickReturn):
    yielding:float=1.
    through:float=1.
    def closed(self):
        super().closed()
        assert 0.<=self.yielding<=1.16 and 0.<=self.through<=1.2
        return self
def ratio(a):
    # Use depth relative to the character. A high rise makes the
    # change from the 2-riser interior to the 1-riser exit more marked.
    height=abs(a.p.rise)
    return a.request.yielding*(.75+.25*smoother(height,.108,.175))
def pitch_weights(a,idx,u):
    pulse=smoother(u,-.562,-.211)*(1.-smoother(u,.092,.644))
    return 1.-ratio(a)*pulse*np.select([idx==0,idx==-1,idx<0],[.247,.116,.048],default=.0)
def lower_arc(a,f,idx,u,y,z,ankle,toe):
    # Use normalised phase so that lengthening the staircase, reversing
    # the plant and changing speed all move the landing window together.
    n=a.schedule['n'];phase=a.passClock-n
    q=ratio(a)
    edge=smoother(u,-.47,-.129)*(1.-smoother(u,.232,.677))
    mid=(idx==-1)*(.011*edge)
    far=(idx==0)*smoother(u,-.457,-.031)*(1.-smoother(u,.086,.356))
    y=y-q*(mid+.024*far)
    z=z-q*.025*far
    f['bend']-=q*RAD*edge*(3.32*(idx==-1)+5.7*(idx==0))
    return y,z
def carry(a,v):
    # The support leg carries the pelvis forward. The chest travels
    # over the landing before the normal arm carriage returns.
    q=ratio(a)
    a.root[:,2]+=q*.031*np.exp(-((v+.048)/.861)**2)
    a.preload-=.006*q*np.exp(-((v-.33)/.616)**2)
def absorb(a,feet,w):
    q=ratio(a)
    # Settle on the load-bearing side before releasing the trailing
    # forefoot, then pass through without an extra vertical push.
    height=a.root[:,1]
    env=smoother(w,-1.26,-.197)*(1.-smoother(w,1.797,3.831))
    compression=.0123*np.exp(-((w-.25)/.56)**2)
    fade=.41*env
    height[:]=mix(height,smooth(height,a.p.hz*.053),q*fade)-q*compression
    for f in feet:
        k,u=indices(a,f['s'])
        rel=a.schedule['k'][k]-a.schedule['n']
        # End a skim and let the front of the foot roll onto the floor.
        step=(rel==1)
        swing=step*smoother(u,-.68,-.27)*(1.-smoother(u,.226,.602))
        f['ank'][:,1]-=.01*swing*q
        gap=step_clearance(a.surface,f['ank'],f['yaw'],f['p'],f['toe'],buffer=.0018)
        f['ank'][:,1]+=envelope(gap+.0008-f['ank'][:,1],a.dt,.033)*env
def shoulder_action(a,r,impact):
    g=a.schedule;hz=a.p.hz;k=a.passClock;c=a.request;up=a.p.rise>0.
    close=np.exp(-((k-g['n']+.013)/1.24)**2) if not up else .0
    inFlight=smoother(k,-1.,.633)if up else (1.-smoother(k,g['n']-.23,g['n']+2.11))
    gain=c.through*inFlight
    # Energy travels through the rib cage before the elbow. A small
    # delayed component comes from actual motion of the load-bearing hip.
    low=smooth(impact,.031*hz)
    tangent=mv(tr(a.R),mv(r[1],EX))
    peer=tangent[:,1]
    noise=0. if up else .011*np.sin(a.phi*2.*PI-.38)
    twist=-(.12*gain)*np.arctan2(-tangent[:,2],tangent[:,0])
    pitch0=gain*(.016*low+.013*close)
    roll=gain*(-.145*peer+noise)
    wake=a.shift(pitch0,-.036)
    # The release begins in the sternum, settles later at the wrist.
    for key,amount in [(2,.40),(3,1.),(4,.637),(5,.189)]:
        adj=xyz(wake*amount,twist*amount,roll*amount)
        r[key]=a.R@adj@tr(a.R)@r[key]
    if not up:
        # Keep watching the floor shortly beyond the last edge.
        amount=c.through*(.145*close+.042*inFlight)
        r[5]=a.R@xyz(amount)@tr(a.R)@r[5]
        r[4]=a.R@xyz(.453*amount)@tr(a.R)@r[4]
    for s,j in [(-1,6),(1,32)]:
        adj=xyz(wake,twist,roll+s*.041*close*low*c.through)
        r[j]=a.R@adj@tr(a.R)@r[j]
        ab=mv(tr(a.R),mv(r[j+1],L[j+2]));swing=np.arctan2(ab[:,2],-ab[:,1])
        angle0=swing-smooth(swing,.224*hz)
        vel=np.tanh(1.63*np.gradient(smooth(angle0,.021*hz),a.t))
        if up:
            hi=(.048*vel-.026*np.sin(2.*PI*a.phi)*s)*gain
            lo=(-.086*vel-.129*angle0)*gain
        else:
            hi=(-.034*vel+.063*low+.026*angle0)*gain
            lo=(.077*vel-.045*(1.+impact)+.019*s)*gain
        hi=smooth(hi,.028*hz);lo=smooth(lo,.034*hz)
        upper=a.R@xyz(hi,twist,roll)@tr(a.R)
        lower=a.R@xyz(lo,twist,roll)@tr(a.R)
        r[j+1]=upper@r[j+1]
        r[j+2]=lower@r[j+2]
        set_world_parent(r,j+3,lower@r[j+3])
def close_return(cfg,debug=False):
    if isinstance(cfg,dict):cfg=GroundedReturn(**cfg)
    return rapid(cfg,debug)

