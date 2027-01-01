"""Land with the intended number of receiving steps and controlled arm swing."""
from vault_settle13 import *
from swing_recover13 import repair_arc
from catch_arm13 import align_arm
from arm_margin13 import reserve
from catch_fix13 import carry
from foot_approach13 import approach as swing_clear
@dataclass
class PressAndSettle(VaultStop):
    finish:str='stand'
    plan:str='flow'
    clear_heel:float=1.
    arc:float=1.
    load_response:float=1.
    hands_free:float=.0
    def validate(self):
        super().validate()
        if not 0.<=self.clear_heel<=1.:raise ValueError('Invalid heel clearance')
        if self.plan not in ('flow','auto','short','extra','carry','legacy'):raise ValueError('Unknown recovery strategy')
        if not .0<=self.arc<=1. or not .0<=self.load_response<=1. or not .0<=self.hands_free<=1.:raise ValueError('Use weights between 0 and 1')
        return self
def combine(x,y,influence):
    if np.ndim(influence)==0 and influence>=1.:return y
    w=np.asarray(influence)
    out=x.copy()
    qa=x[:,3:207].reshape(-1,51,4)
    qb=y[:,3:207].reshape(-1,51,4)
    qb=np.where((dot(qa,qb)<0.)[:,:,None],-qb,qb)
    control=w[:,None,None] if w.ndim else w
    out[:,3:207]=unit(mix(qa,qb,control)).reshape(len(x),-1)
    out[:,:3]=mix(x[:,:3],y[:,:3],w[:,None]if w.ndim else control)
    if w.ndim:out[w<=.0]=x[w<=.0]
    return out
def weight_through(x,a,amount):
    if not amount:return x
    tau=a.t-a.landing
    cue=NS(relative=tau,catch=a.lead,q=a.stream,p=NS(right=a.p.left),hz=a.hz)
    fixed=carry(x,cue,amount)
    # Small high-frequency corrections around the loaded foot.
    protect=smoother(tau,-.025,.126)
    return combine(x,fixed,protect)
def follow(x,a,amount,net):
    if amount<=0.:return x
    tau=a.t-a.landing
    # The earlier hand-to-bar solve is untouched. Only after leaving,
    # generate a short balance response from this motion of the torso and legs.
    age=(tau+.03)/np.clip(a.lead+.66,.85,1.47)
    force=.62+.27*ease(a.catchV,2.05,3.912)+.113*a.p.drop
    event=NS(t=a.t,hz=a.hz,relative=tau+.021,u=age,p=NS(force=force))
    old=x
    y=align_arm(old,event,net,amount,.012,.69*force)
    active=smoother(tau,-.08,.089)*(1.-smoother(age,.812,1.03))
    y=reserve(y,a.t,active,.088)
    y=combine(old,y,active)
    return y
def halt_after(config,debug=False,net=None,transfer=None,arms=None):
    q=PressAndSettle(**config)if isinstance(config,dict)else config
    q.validate()
    chosen={'legacy':0,'auto':6,'flow':7,'short':3,'extra':4,'carry':5}[q.plan]
    x,a=land_steady(q,True,net,chosen)
    if q.finish=='stand':
        after=x
        if q.arc:
            new=repair_arc(after,a,transfer,1)
            if hasattr(a,'return_arc'):
                # For a short gathering step the existing controller
                # already follows a small arc. Preserve its quick plant.
                amp=ease(a.return_arc.d,.89,1.316)
                after=combine(after,new,amp*q.arc)
        after=weight_through(after,a,q.load_response)
        after=follow(after,a,q.hands_free,arms)
        x=swing_clear(after,a.t,plane=-q.drop,start=a.second+.081,strength=q.clear_heel)
        a.events=[v for v in a.events if v[0]!='站稳']
        a.events.append(['站稳',float(min(a.t[-1]-.049,max(a.landing+.744,a.stream.ctrl.event_time(1.26)+.052)))])
    assert np.isfinite(x).all()
    return (x,a)if debug else x
