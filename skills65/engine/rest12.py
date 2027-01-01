"""Quiet standing and non-periodic preparation and settling for moving gestures.
Only the cross-spectral factors and stance regression are loaded at generation.
"""
from phase12 import *
from feet12 import solve_legs,rocker,smoother_min,soft_envelope
from kin12 import smoother
@lru_cache(1)
def rest_model():
    with np.load(model_folder()/'M1/rest.npz',allow_pickle=False) as z:return dict(z)
def stance_signal(t,seed,width,stagger,weight,life=1.):
    model=rest_model()
    rng=np.random.default_rng(seed+1883)
    cond=np.stack(np.broadcast_arrays((np.asarray(width)-.19)/.052,np.asarray(stagger)/.083,np.asarray(weight)/.037,np.ones_like(t)),1)
    y=cond@model['response']
    m=model['modes']
    # Jitter subband frequencies, keeping the same random phase for a whole-body mode.
    # Independent frequencies for different modes avoid a perfectly repeating period.
    f=model['hz'][:,None]+rng.uniform(-.069,.069,m.shape[::2])
    a=rng.uniform(-PI,PI,m.shape[::2])
    e=np.exp(1j*(2*PI*t[:,None,None]*f[None]+a[None]))
    d=(np.einsum('thk,hck->tc',e,m).real*np.sqrt(2.))
    excursion=np.sqrt(np.sum(np.abs(m)**2,axis=(0,2)))
    d=2.3*excursion*np.tanh(d/np.maximum(.00001,2.3*excursion))
    y+=life*d
    return dict(zip(model['names'].tolist(),y.T))
def apply_stand(a,s,quiet,look=None):
    """Combine the same measured quiet dynamics with takeoff and recovery motions."""
    p=a.p
    if look is None:look=quiet
    y=a.y
    a.rest_signal=s
    y['hip_yaw']=mix(y['hip_yaw'],s['hip_yaw'],quiet)
    y['hip_roll']=mix(y['hip_roll'],s['hip_roll'],quiet)
    y['chest_yaw']=mix(y['chest_yaw'],s['chest_yaw'],quiet)
    y['chest_roll']=mix(y['chest_roll'],s['chest_roll'],quiet)
    y['side_bend']=mix(y['side_bend'],-s['tilt'],quiet)
    y['pitch']=mix(y['pitch'],s['pitch'],quiet)
    a.add_hip_pitch=a.add_hip_pitch+(s['hip_pitch']+.042)*quiet
    a.head_idle=look
    a.bias=a.bias+quiet*(s['height']-.903)
def stand_bounds(a):
    p=a.p;t=a.t;u=a.tau;d=u-a.n
    quiet=1.-smoother(u,-1.85,-.48)+smoother(d,.93,2.29)
    end=smoother(u,.22,a.n+.56)
    offset=mix(-.046*a.first_sign,.114*a.last_sign,end)
    weight=mix(.031*a.first_sign,-.034*a.last_sign,end)
    s=stance_signal(t,p.seed,p.stance,offset,weight,p.life*.84)
    old=a.sway.copy()
    a.sway=mix(a.sway,s['weight'],quiet)
    a.root+=mv(a.R,V(a.sway-old,0,(s['depth']-.040)*quiet))
    look=1.-smoother(u,-2.1,-.98)+smoother(d,.5,1.92)
    a.armrest=1-smoother(u,-1.33,-.16)+smoother(d,.62,1.69)
    apply_stand(a,s,quiet,look)
@dataclass
class Idle:
    seconds:float=7.2
    hz:int=60
    seed:int=244
    life:float=.90
    stance:float=.184
    stagger:float=.073
    support:float=-.025
    transfer:tuple=()
    arm:float=1.
    heading:float=0.
    gaze:tuple=()
class Still:
    def __init__(self,p):
        self.p=p
        self.dt=1/p.hz
        self.t=t=np.arange(round(p.seconds*p.hz)+1)/p.hz
        self.seed=np.random.default_rng(p.seed)
        q0=self.q0=np.zeros_like(t)
        self.h=q0+p.heading*RAD;self.R=ry(self.h)
        self.runs=self.walkweight=self.armlife=self.extra_lean=self.extra_side=self.upper_swing=q0
        self.gaze_lead=self.pose_lead=self.extra_yaw=self.extra_roll=self.eyes=self.tilt_corr=q0
        self.add_hip_pitch=self.bias=q0
        target=interpolate(t,p.transfer,p.support)
        target=np.clip(target,-.067,.067)
        s=stance_signal(t,p.seed,p.stance,p.stagger,target,p.life)
        if p.transfer:
            # Hands swing around moving shoulders, lagging the weight transfer.
            # Slow displacement and the brief acceleration response are separate.
            lag=target-np.interp(t-.186,t,target)
            turn=np.gradient(interpolate(t,p.gaze,0.)*RAD,t)
            hip=smooth(np.gradient(target,t),p.hz*.079)
            twist=smooth(turn,p.hz*.106)*.052
            for side,name in [(-1,'l_'),(1,'r_')]:
                s[name+'ua']+=side*(twist-.117*hip)+.087*hip
                s[name+'fore']+=np.interp(t-.084,t,side*(twist*1.4-.263*hip)+.10*hip)
                s[name+'out']-=side*(lag*1.22-.26*target)
                s[name+'spread']-=side*(np.interp(t-.107,t,lag)*2.13-.38*target)
            s['hip_yaw']-=twist*.46
            s['chest_yaw']+=twist*.85
        self.y={k:q0 for k in phase_model().ch}
        self.armrest=self.one=np.ones_like(t)
        self.window=slice(None)
        apply_stand(self,s,self.one)
        self.gaze_lead=interpolate(t,p.gaze,0.)*RAD
        self.sway=s['weight'];self.depth=s['depth']-.043
        self.root=mv(self.R,V(self.sway,.903+self.bias,self.depth))
    def shift(self,x,d):return np.interp(self.t+d,self.t,x)
    def get(self,s,k):return self.y[('r_'if s>0 else'l_')+k]
def standing(p,debug=False):
    from body12 import torso,arms
    from feet12 import straight_hip
    if isinstance(p,dict):p=Idle(**p)
    assert .3<=p.seconds<=120 and .13<=p.stance<=.32 and abs(p.stagger)<=.24
    a=Still(p)
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    feet=[];maxes=[];desired=[]
    for s,j in [(-1,69),(1,83)]:
        pitch=0.*a.t
        h,_=rocker(pitch,pitch)
        h0=.115*s-.026*np.sign(p.stagger)
        ankle=mv(a.R,V(s*p.stance*.5,h,-.043+.5*s*p.stagger))
        foot=dict(s=s,ank=ankle,p=pitch,toe=pitch,yaw=a.h+h0,pole=.094*s+.012*np.sign(p.stagger))
        feet.append(foot)
        diff=ankle-a.root-mv(r[1],L[j])
        la,lb=length(L[j+1]),length(L[j+2])
        h2=diff[:,0]**2+diff[:,2]**2
        k0=a.root[:,1]+diff[:,1]
        knee=a.rest_signal[('l'if s<0 else'r')+'_knee']
        maxes.append(k0+np.sqrt(np.maximum(.07,(la+lb-.00146)**2-h2)))
        desired.append(k0+np.sqrt(np.maximum(.07,la*la+lb*lb+2*la*lb*np.cos(knee)-h2)))
    top=smoother_min(np.stack(maxes),.0012)
    target=mix(a.root[:,1],np.mean(desired,0),.74)
    diff=soft_envelope(target-top,p.hz*.096,.002)
    a.root[:,1]=target-.0016*np.logaddexp(0,diff/.0016)
    a.root[:,1]-=.0006*np.logaddexp(0,(a.root[:,1]-top)/.0006)
    a.vertical=a.root[:,1]-.903
    solve_legs(a,feet,r)
    torso(a,r);arms(a,r)
    a.feet=feet;a.world=r
    y=from_world(a.root,r)
    return (y,a)if debug else y
