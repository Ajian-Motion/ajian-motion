"""M8.1. Constant-velocity and easing half circles, including turns beyond
one local support window. Keep a true velocity trough for a rounded turn.
For a near-zero speed reversal use the impulse controller (M9) instead.
"""
from corner13 import *
from steer12 import learned_turn
from phase12 import integrate
from dataclasses import dataclass
@dataclass
class Sweep(Corner):
    turn:float=-174.
    enter:float=3.68
    apex:float=1.857
    exit:float=3.4
    width:float=1.875
    # signed: positive values produce a sharper but still rolling centre
    # and negative values spread the rotation over a longer arc.
    tightness:float=.348
    effort:float=.66
    def checked(self):
        if not (all(.57<=z<=5.52 for z in (self.enter,self.exit,self.apex))and 14.<=abs(self.turn)<=213.
               and .91<=self.width<=5.86 and .78<=self.before<=8 and .78<=self.after<=8 and abs(self.start)<=360.
               and .89<=self.tempo<=1.15 and .69<=self.arm<=1.36 and .0<=self.life<=1.42 and 30<=self.hz<=96
               and -.98<=self.tightness<=.96 and .0<=self.effort<=1. and abs(self.turn)/self.width<=151.):
            raise ValueError('Unsupported through turn')
        if self.plan not in ('base','swing','forecast','select','outer','phase') or self.repair not in ('plain','adaptive','brake','place') or self.flags not in ('mix','constant','profile'):
            raise ValueError('Unknown support or swing strategy')
        if type(self.entry_free)is not bool or not 0<=self.upper<=1.1:raise ValueError('Unknown timing choice')
        return self

def course_of(q):
    q.checked()
    span=q.width
    view=q.centre
    # 23 knots are samples of an analytic speed/heading field only.
    u=np.linspace(-1.,1.,23)
    strength=.22+.20*q.tightness
    power=(1.-smoother(abs(u),.85-.781*strength,1.))
    peak=np.exp(-.5*(u/(.411-.167*q.tightness))**2)
    power*=1.+max(0.,q.tightness)*4.0*peak
    yaw0=integrate(power,u);yaw0/=yaw0[-1]
    angles=tuple((view+.5*x*span,q.start+q.turn*y)for x,y in zip(u,yaw0))
    before=np.where(u<=.0,q.enter,q.exit)
    change=smoother(abs(u),0.,1.)
    shift=mix(change,np.minimum(1.,np.abs(u)*1.253),.38+.2*q.tightness)
    velocities=mix(np.full_like(u,q.apex),before,shift)
    speeds=tuple((view+x*.538*span,v)for x,v in zip(u,velocities))
    burst=()if np.max(velocities)<3.48 else tuple((t,float(ease(v,3.095,4.863))*(.7+.3*q.effort))for t,v in speeds)
    return Walk(seconds=q.length,gait='mix',hz=q.hz,angles=angles,speeds=speeds,
         version='D_multi',seed=q.seed,heading=q.start,burst=burst,phase=q.clock,arm=q.arm,
         life=q.life,tempo=q.tempo)

class SweepTime(TurnClock):
    def __init__(self,q,net,override=None,unchanged=False):
        self.bend=q;self.net=net;self.override=override;self.unchanged=unchanged
        Timeline.__init__(self,course_of(q))
        learned_turn(self)

def out_of_bend(a):
    # The previous model looked as if the torso and arms reached a neutral
    # slow jog exactly when force was needed most. Prepare for the exit while
    # the support foot is still on the inside of the curve.
    q=a.bend
    t=a.t;d=t-q.centre
    fast=ease(max(q.enter,q.exit),1.98,4.18)
    load=fast*q.effort
    g=1.-smoother(abs(d),.14*q.width,.65*q.width)
    if load<=.0:return
    effort=ease(np.gradient(smooth(a.v,.08*q.hz),t),-.07,2.89)
    pressure=smooth(abs(a.heading_speed)*a.v,.063*q.hz)
    lean=np.sign(q.turn)*np.clip(pressure/9.8,.0,.744)
    a.extra_side=a.extra_side+.142*load*g*lean
    a.extra_roll=a.extra_roll-.064*load*g*lean
    a.tilt_corr=a.tilt_corr-.074*load*g*lean
    a.extra_lean=a.extra_lean+load*g*(.057+.157*effort)
    a.bias=a.bias-load*g*(.024+.026*ease(pressure,2.61,6.98))
    a.upper_swing+=load*g*(.037-.213*effort)
    inside=1. if q.turn>0 else -1.
    for j,s in enumerate((-1.,1.)):
        k='l_'if s<0 else 'r_'
        w=load*g
        # Balance the arm that faces the inside against knee clearance.
        side=1. if inside==s else -1.
        a.y[k+'out_arm']+=w*(.091-.042*side)
        a.y[k+'out_fore']+=w*(.049+.057*side)
        a.y[k+'up_arm']+=w*(side*.062-.081*effort)
        a.y[k+'fore']+=w*(side*.101+.103*effort-.113*(1.-effort))
    a.eyes+=.034*load*g
def sweep(params=None,debug=False,*,models=None):
    q=Sweep(**params)if isinstance(params,dict)else params or Sweep()
    q.checked()
    if models is None:models=(weights('M8'),upper_model('M8'),lift_model('M8'))
    net,upper,lift=models
    start=SweepTime(q,net,None,True)
    prior=start.support13
    prior.delta=.0;prior.new=prior.old
    options=decision(q,None,prior) if q.plan!='base'else [None]
    trials=[];done=[]
    for k in options:
        a=start if k is None else SweepTime(q,net,None if k=='forecast'else k)
        ctrl=a.support13
        if any(abs(float(ring(ctrl.new-s)))<.014 for s in done):continue
        done.append(ctrl.new)
        if q.plan not in ('phase','base','swing'):
            upper_response(a,upper,q.upper);out_of_bend(a)
        if q.plan in ('base','phase'):x=render(a)
        else:x=solve_approach(a,lift,q.repair,guard=q.flags)
        score=rate(x,a,ctrl,prior)
        if not np.isfinite(x).all() or not np.isfinite(score['score']):raise ValueError('Invalid sweep')
        trials.append((score,x,a,k))
    j=min(range(len(trials)),key=lambda k:trials[k][0]['score'])
    _,x,a,key=trials[j]
    a.events=[['入弯',q.before],['换重心',q.centre],['向外加速',q.centre+.296*q.width]]
    a.scores=[dict(val,option=opt)for val,_,__,opt in trials];a.choice=j
    return (x,a)if debug else x
