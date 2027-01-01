"""Runtime phases for real-valued speed, left/right lead and evolving step context.
Reads population statistics only. Source IDs and poses have no API here."""
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import os
import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.integrate import cumulative_trapezoid
from scipy.ndimage import gaussian_filter1d
from kin12 import PI,RAD,LEG,ID,ry,xyz,degrees,mat,mv,V,smooth,unit,flat,dot,length,ease,mix,wrap,align,angle,tr,L,T,ids,par,J,from_world,fixq
def model_folder():
    return Path(os.environ.get('AM12_MODELS',str(Path(__file__).resolve().parent/'models')))
def harmonics(phase,h):
    phi=np.asarray(phase)[...,None]*(2*PI)*np.arange(1,h+1)
    return np.concatenate([np.ones_like(phi[...,:1]),np.cos(phi),np.sin(phi)],axis=-1)
def time_noise(x,keys,grain,sd=1.,offset=0.):
    x=np.asarray(x)/grain+offset
    grid=np.arange(np.floor(x.min())-2,np.ceil(x.max())+3)
    z=keys.standard_normal(size=(len(grid),))
    return CubicSpline(grid,np.clip(z,-2,2))(x)*sd
def sample(x,v,t):
    v=np.asarray(v)
    if v.ndim==1:return np.interp(t,x,v)
    return np.stack([np.interp(t,x,q)for q in v.T],axis=1)
def integrate(v,t):return cumulative_trapezoid(v,x=t,axis=0,initial=0.)
def limit(v,lo,hi,soft=.015):
    u=lo+soft*np.logaddexp(0,(v-lo)/soft)
    return hi-soft*np.logaddexp(0,(hi-u)/soft)
@lru_cache(None)
def phase_model(running=False):
    with np.load(model_folder()/('M4'if running else 'M1')/'phase12.npz',allow_pickle=False) as z:
        return PhaseModel(dict(z))
class PhaseModel:
    def __init__(self,d):
        v=d['velocity']; self.v=v
        self.tempo=PchipInterpolator(v,d['natural'][:,0])
        self.mean=CubicSpline(v,d['coeff'],axis=0,bc_type='natural')
        self.stats=PchipInterpolator(v,d['natural'],axis=0)
        self.ch=d['channels'].tolist()
        self.modes=d['modes']
    def evaluate(self,velocity,phase,seq,variation):
        v=np.clip(velocity,*self.v[[0,-1]])
        m=self.mean(v);f=harmonics(phase,(m.shape[1]-1)//2)
        x=np.einsum('ni,nij->nj',f,m)
        u=self.stats(v)
        # Multi-step fluctuations have coupled shoulder, arm and trunk behaviour.
        h=harmonics(phase,3)
        modes=np.stack([time_noise(phase,seq,1.27+(.33*(k%4)),.64,.33*k)for k in range(len(self.modes))],axis=1)
        dv=np.einsum('ni,nk,kij->nj',h,modes,self.modes)
        softness=np.array([.07 if key.endswith(('_az','_ay','_knee','_alpha','_side','_footp','_footy','_ax','_pole')) else .16 if key in ('depth','height','sway') else .82 for key in self.ch])
        y=x+dv*softness[None,:]*variation
        return y,u
@dataclass
class Walk:
    seconds:float=5.
    speed:float=1.18
    hz:int=60
    gait:str='walk'
    seed:int=244
    life:float=.85
    tempo:float=1.
    phase:float=.12
    left_lead:bool=False
    arm:float=1.
    stride_width:float=1.
    heading:float=0.
    version:str='C'
    speeds:tuple=()
    angles:tuple=()
    runner:str="auto"
    effort:float=0.
    burst:tuple=()
    power_gain:float=1.
    variation:float=None
    bank:float=1.
    fist:float=0.
    def closed(self):
        assert 0<=self.bank<=1.05
        assert self.variation is None or 0<=self.variation<=1.24
        assert 0<=self.power_gain<=1.34
        assert self.runner in ('raw','field','kinetic','auto') and -1.5<=self.effort<=1.5 and -1.<=self.fist<=1.
        assert .45<=self.seconds<=90 and self.gait in ('walk','run','mix','sprint')
        assert 24<=self.hz<=180 and 0<=self.life<=1.6 and .82<=self.tempo<=1.23
        assert .64<=self.arm<=1.4 and .65<=self.stride_width<=1.5
        return self
def interpolate(t,knots,value):
    if not len(knots):return np.full_like(t,value)
    a=np.asarray(knots,float)
    assert np.all(np.diff(a[:,0])>0)
    return PchipInterpolator(a[:,0],a[:,1])(np.clip(t,a[0,0],a[-1,0]))
class Timeline:
    """Continuous phase. Pre- and post-roll allow the same solver at both ends."""
    def __init__(self,settings):
        p=self.p=settings.closed(); self.seed=np.random.default_rng(p.seed)
        hz=p.hz;self.dt=1./hz;self.pad=2*hz
        self.t=t=np.arange(-self.pad,int(round(p.seconds*hz))+1+self.pad)/hz
        self.window=slice(self.pad,len(t)-self.pad)
        self.q0=np.zeros_like(t);self.one=np.ones_like(t)
        self.v=interpolate(t,p.speeds,p.speed)
        self.angular(t)
        self.phase_profile()
        if type(self) is Timeline and len(p.angles) and np.ptp(self.heading)>1.e-6:
            from steer12 import learned_turn
            learned_turn(self)
    def angular(self,t):
        self.heading=heading=interpolate(t,self.p.angles,self.p.heading)*RAD
        self.heading_speed=np.gradient(heading,t)
        self.heading_slow=smooth(heading,.095*self.p.hz)
        self.path=integrate(V(self.v*np.sin(heading),self.q0,self.v*np.cos(heading)),t)
        self.path-=self.path[self.pad].copy()
        self.s=integrate(self.v,t);self.s-=self.s[self.pad]
    def phase_profile(self):
        p=self.p;t=self.t;v=self.v
        self.runs=r=np.zeros_like(t) if p.gait=='walk' else np.ones_like(t) if p.gait in ('run','sprint') else ease(v,1.73,2.29)
        self.pace_v=pv=np.maximum(v,.63)
        c=np.zeros_like(t)
        for f,w in [(False,1-r),(True,r)]:
            if np.max(w)<1e-8:continue
            m=phase_model(f)
            c+=m.tempo(np.clip(pv,*m.v[[0,-1]]))*w
        if p.gait=='sprint' or len(p.burst):
            from rush12 import request
            goal=np.interp(pv,[2.65,3.65,4.5,5.45,6.54],[179.,193.,201.,208.,218.])
            c=mix(c,goal,.44*request(p,t,v))
        self.c0=c
        self.cad=cad=c*p.tempo*(1+p.life*(time_noise(t,self.seed,.93,.009)+time_noise(t,self.seed,2.12,.007)))
        phi=integrate(cad/120,t);phi=phi-phi[self.pad]+p.phase+(.5 if p.left_lead else 0)
        self.phi=phi
        self.decode()
    def decode(self):
        r=self.runs; stats=0.;features=0.
        for f,w in [(False,1-r),(True,r)]:
            if np.max(w)<1e-8:continue
            m=phase_model(f)
            x,a=m.evaluate(self.pace_v,self.phi,self.seed,self.p.life)
            features=features+w[:,None]*x;stats=stats+w[:,None]*a
        self.stats=stats
        self.y={k:features[:,j] for j,k in enumerate(m.ch)}
        self.ratio=self.pace_v*120/self.cad/LEG/np.maximum(stats[:,5],.15)
        if self.p.version.startswith('D'):
            from learned12 import prediction
            prediction(self)
        self.running_mode=('kinetic' if (self.p.version.startswith('D') or self.p.gait=='sprint' or len(self.p.burst)) else 'raw') if self.p.runner=='auto' else self.p.runner
        if self.running_mode=='kinetic' and np.max(r)>0.:
            from running12 import kinetic
            kinetic(self)
        if self.p.gait=='sprint' or len(self.p.burst):
            from rush12 import stride,align_trunk
            stride(self)
            from runner_variation12 import sample as varied
            varied(self)
            self.prepare()
            align_trunk(self)
        else:
            if self.p.variation is not None:
                from runner_variation12 import sample as varied
                varied(self)
            self.prepare()
    def prepare(self):
        self.h=self.heading_slow
        self.R=ry(self.h)
        self.sway=self.y['sway']*LEG
        self.depth=self.y['depth']*LEG
        self.vertical=self.y['height']*LEG
        self.root=self.path+mv(self.R,V(self.sway,0,self.depth))
        self.theta_turn=self.heading_speed
        self.propel=np.gradient(self.v,self.t)
        self.walkweight=self.one
        self.armlife=self.one
        self.extra_lean=self.q0
        self.extra_side=self.q0
        self.pose_lead=self.q0
        self.gaze_lead=self.q0
        self.lean_angle=self.q0
        self.extra_yaw=self.q0
        self.extra_roll=self.q0
        self.bias=self.q0
        self.add_hip_pitch=self.q0
        self.tilt_corr=self.q0
        self.upper_swing=self.q0
        self.eyes=self.q0
        self.events={}
    def get(self,s,k):
        return self.y[('r_'if s>0 else'l_')+k]
    def shift(self,x,d):
        return sample(self.t,x,self.t+d)
    def times(self,phase):
        return np.interp(phase,self.phi,self.t)
    def at(self,value,phase):return sample(self.phi,value,phase)
