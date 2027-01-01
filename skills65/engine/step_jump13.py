"""Blend a learned response for driving one knee upward into a ballistic
ledge jump. The two intents keep distinct jump height and contact timing."""
from edge_up13 import *
from approach_field13 import estimate as rise_prediction
@dataclass
class ApproachStep(UpStep):
    intent:str='jump'
    arm_response:float=.713
    leg_response:float=.614
    head_response:float=.783
    model_mix:float=1.
    def check(self):
        super().check()
        if self.intent not in ('jump','bound'):raise ValueError('Intent must be jump or bound')
        if any(not .0<=b<=1. for b in (self.arm_response,self.leg_response,self.head_response,self.model_mix)):
            raise ValueError('Controls are 0..1')
        return self
def gait_motion(q):
    p=ascender(q)
    if q.intent=='bound':
        # A running stride onto the next level. Flight time reflects both
        # the higher plane and the room to get the toe over the edge.
        rise=-q.drop
        duration=max(np.sqrt(2.*max(.0,rise-.039)/9.81)+.014,.243+.245*rise-.022*(q.speed-2.798))
        duration=max(duration,(.66-.05*rise)/(np.cos(q.angle*RAD)*q.speed))
        vel=4.905*duration+(rise-.039)/duration
        p.height=np.clip(vel**2/19.62,rise-.038+.003,.413)
    return p
def blend_up(a,q,net=None):
    # Compare to the same model without conditioning the task's speed and
    # rise. Keep the neutral predictor independent of the individual request.
    from approach_field13 import approach_model,basis
    if net is None:net=approach_model()
    raw=rise_prediction(net,q.speed,a.end,-q.drop,a.d,a.u)
    fixed=basis(a.u,net['intercept'].shape[0])@net['intercept']
    v=mix(fixed,raw.signals,q.model_mix)
    dyn=mix(net['continuation'],raw.dynamic,q.model_mix)
    a.rise_fit=raw
    d=a.t
    zone=smoother(d,-.326,-.17)*(1.-smoother(d,a.d+.136,a.d+.358))
    high=ease(q.height+q.drop,.077,.252)
    sign=1. if q.intent=='bound'else 1.-.35*high
    w=q.arm_response*zone*sign
    # Preserve only some of the sagittal motion from the long jump. For
    # short steps keep the counter-arm from the regular gait. The elbow
    # angle generalizes less reliably than direction and gets lower gain.
    for k,side in ((0,'l_'),(7,'r_')):
        for f,tag in ((0,'upper'),(3,'lower')):
            names=[side+tag+h for h in 'XYZ']
            orig=np.column_stack([a.m[txt]for txt in names]);field=v[:,k+f:k+f+3]
            power=w*(1. if f==0 else .88)
            body=unit(mix(unit(orig),unit(field),power[:,None]))
            for i,n in enumerate(names):a.m[n]=body[:,i]
        old=a.m[side+'bend']
        centre=np.clip(v[:,k+6],.33,1.741)
        a.m[side+'bend']=mix(old,centre,.59*w)
    k=q.leg_response*zone
    for start,side in ((14,'l_'),(16,'r_')):
        for i,channel in enumerate(('alpha','knee')):
            key=side+channel
            gain=.737 if side=='l_'else .493
            a.m[key]=mix(a.m[key],v[:,start+i],gain*k)
    for i,key in ((18,'pitch'),(20,'hip_yaw'),(21,'chest_yaw'),(22,'head_pitch')):
        if i==22:
            anticip=.05*smoother(d,-.584,-.223)*(1.-smoother(d,a.d-.023,a.d+.218))
            a.m[key]=mix(a.m[key],np.clip(v[:,i],.156,.56)+anticip,q.head_response*zone)
        else:a.m[key]=mix(a.m[key],v[:,i],k*.50)
    # A higher leading knee goes with a shallower drive at the ankle
    # and an earlier receiving leg. Do not move either support point.
    full=float(q.intent=='bound')
    a.m['height']=mix(a.m['height'],np.interp(d,[.0,a.d],[dyn[0],dyn[1]]),k*(.62+.23*full))
def solve_rise(cfg,debug=False,net=None):
    q=ApproachStep(**cfg)if isinstance(cfg,dict)else cfg
    q.check()
    p=gait_motion(q)
    a=setup_up(q,p,lambda obj,settings:blend_up(obj,settings,net))
    guard_riser(a,q)
    x,a=exit_up(a,q)
    return (x,a)if debug else x
