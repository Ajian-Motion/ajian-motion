"""M9 | continuous cut-and-go or reversal.
The path is the integral of two world-direction velocity commands. At a
reversal the direction of motion is undefined momentarily. Pelvis, gaze and
feet therefore use independent orientation channels, not atan2(velocity).
"""
from dataclasses import dataclass,replace
from types import SimpleNamespace
from functools import lru_cache
from scipy.fft import idct
from pathlib import Path
import os
from kin12 import *
from phase12 import Timeline,Walk,integrate,limit
from body12 import arms,torso
from feet12 import rocker,foot_plan,straight_hip,vertical,solve_legs
from couple12 import joint_solve
from action12 import spine
@dataclass
class Redirect:
    speed:float=3.92
    exit:float=3.21
    degrees:float=174.
    before:float=2.146
    after:float=2.246
    urgency:float=.77
    lean:float=1.
    drive:float=.927
    tempo:float=1.
    pause:float=.0
    life:float=.843
    seed:int=2881
    hz:int=60
    alignment:float=.0
    side:str='auto'
    learn:float=1.
    def checked(self):
        if not (1.32<=self.speed<=5.29 and 1.25<=self.exit<=5.03 and 54.<=abs(self.degrees)<=180.
                and 1.25<=self.before<=9 and 1.25<=self.after<=9 and .0<=self.urgency<=1.
                and .72<=self.lean<=1.17 and .45<=self.drive<=1.16 and .869<=self.tempo<=1.14
                and .0<=self.pause<=.25 and 0.<=self.life<=1.3 and .0<=self.learn<=1. and
                -180<=self.alignment<=180 and self.side in ('auto','in','out')and 30<=self.hz<=96):
            raise ValueError('Outside the calibrated change-of-direction task')
        if self.pause>.0 and abs(self.degrees)<135.:raise ValueError('A sustained hold requires a reversing step')
        return self
@lru_cache(1)
def learned():
    with np.load(Path(os.environ['AM12_MODELS'])/'M9/transition.npz',allow_pickle=False)as z:return dict(z)
def cell(model,q):
    def interp(x,k,r):
        i=np.clip(np.searchsorted(k,x),1,len(k)-1)
        return mix(r[i-1],r[i],lin(x,k[i-1],k[i]))
    v=max(q.speed,q.exit)
    v0=interp(v,model['v'],model['terms'])
    w=interp(abs(q.degrees),model['angle'],v0)
    grid=model['grid']
    feat=idct(w,n=len(grid),axis=0,norm='ortho')
    return dict(zip(model['labels'],feat.T)),grid
def turn_parameters(q,model):
    q.checked()
    y,g=cell(model,q)
    v=max(q.speed,q.exit)
    fast=ease(v,1.44,3.91)
    inverse=smoother(abs(q.degrees),96.,173.)
    load=(.59+.41*fast)*(.71+.29*inverse)*q.drive
    foot=(1 if q.degrees>0 else -1)
    outward=bool(inverse>.402 or y['support'][0]>.54)
    if q.side!='auto':outward=q.side=='out'
    duration=(1.14+.234*inverse+.197*ease(v,2.94,4.96))*(1.168-.276*q.urgency)
    # A let-up and a complete stop need different centre velocity. The
    # average speed through the bend is not a constant-velocity rotation.
    change=abs(q.degrees)*RAD
    ratio=np.clip(y['demand'][0],.055,.947)
    speed_min=np.cos(.5*change)
    factor=1.+(.27*q.learn)*np.clip((ratio-speed_min)/max(.38,speed_min),-.38,.265)
    # The carrier sets limb coordination, not the commanded translation.
    band=1.816+.51*fast-.183*inverse
    centreSpeed=min(.75*(q.speed+q.exit),max(band,(q.speed+q.exit)*(.42-.12*inverse)))
    return SimpleNamespace(y=y,g=g,v=v,fast=fast,sharp=inverse,load=load,side=foot,outside=outward,
       length=duration,curve=q.degrees*RAD,ratio=factor,carrier=centreSpeed,land=-foot if outward else foot)
def foot_at(plan,q):
    return -.026-.036*plan.sharp-.015*q.pause/.25
class TravelPulse(Timeline):
    def __init__(self,q,d):
        self.request=q;self.cut=d
        mid=q.before
        nominal=((.0,q.speed),(mid-.868,q.speed),(mid-.126,d.carrier),
             (mid+q.pause+.111,d.carrier),(mid+.856+q.pause,q.exit))
        energy=tuple((s,float(ease(v,3.67,5.269))*.949)for s,v in nominal)if d.v>3.78 else ()
        cfg=Walk(seconds=q.before+q.after+q.pause,version='D_multi',hz=q.hz,gait='mix',speed=q.speed,
             speeds=nominal,seed=q.seed,tempo=q.tempo,life=q.life,burst=energy)
        super().__init__(cfg)
    def decode(self):
        q=self.request;d=self.cut
        u=self.t-q.before-q.pause*.5
        # One support interval carries the turn. Spread any extra pause
        # over the leg's loading and unloading without freezing all channels.
        pause=q.pause
        phaseRate=self.cad/120.
        active=np.exp(-.5*((u+.036)/(.228+.41*pause))**2)
        target=(1.395-.249*d.sharp+.017*d.fast)/(.982+1.61*pause)
        v=mix(phaseRate,target,active)
        self.cad=v*120.
        clock=integrate(v,self.t)
        at=foot_at(d,q)
        self.phi=clock-np.interp(at,u,clock)+(.191+.015*d.sharp)+(.5 if d.land<0 else .0)
        super().decode()
def align_clock(a):
    d=a.cut;q=a.request;ratio=q.speed/(q.speed+q.exit)
    u=a.t-q.before-.5*q.pause
    n=q.hz
    intro=np.interp(ratio,smoother(np.linspace(.0,1.,601)),np.linspace(.0,1.,601))
    ct=np.sign(u)*np.maximum(.0,abs(u)-.5*q.pause)
    w=smoother(ct/d.length+intro)
    left=q.speed*(1.-w)
    right=q.exit*w
    if q.pause:
        k=smoother(-u,.5*q.pause,.5*q.pause+.137)
        m=smoother(u,.5*q.pause,.5*q.pause+.137)
        left*=k+m;right*=k+m
    force=np.exp(-.5*(u/.26)**2)
    flow=(V(u*.0,u*.0,left)+V(right*np.sin(d.curve),u*.0,right*np.cos(d.curve)))*(1.+(d.ratio-1.)*force[:,None])
    a.path=integrate(flow,a.t)
    a.path-=a.path[a.pad].copy()
    a.travel_velocity=flow
    # Angular time progresses while a planted foot brakes the pelvis.
    stretch=1.107-.136*q.urgency+.13*(1-d.fast)+q.pause*.916
    angular=u/stretch
    response=lambda k:np.interp(angular,d.g,d.y[k])
    d.open=response
    r=np.sign(d.curve)
    def angle_signal(k,offset):
        known=response(k)
        start=-.61+offset;end=.549+offset
        free=smoother(angular,start,end)
        z=mix(free,known,q.learn*.879)
        z=z*smoother(angular,-.82,-.32)
        z=mix(z,1.,smoother(angular,.307,.814))
        return smooth(z,.032*n)*d.curve
    hip=angle_signal('hip',-.042)
    neck=angle_signal('gaze',-.155)
    rib=angle_signal('chest',-.091)
    neck=hip+limit(neck-hip,-.967,.967,.047)
    # The torso, hips and eyes do not rotate as a rigid block.
    d.hip=hip;d.rib=rib;d.neck=neck;d.u=u
    d.active=smoother(angular,-.933,-.441)*(1.-smoother(angular,.345,.796))
    d.body=smoother(angular,-.831,-.287)*(1.-smoother(angular,.211,.747))
    a.h=hip;a.R=ry(hip);a.heading=hip;a.heading_slow=hip
    a.heading_speed=np.gradient(hip,a.t)
    a.ratio*=1.-(.078+.415*d.sharp)*d.body
    a.sway*=1.-.476*d.active
    a.depth*=1.-.787*d.active
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))
    a.s=integrate(length(flow),a.t)
    a.extra_yaw=-.622*d.active*a.y['hip_yaw']
    a.pose_lead=(rib-hip)-.476*d.active*a.y['chest_yaw']
    a.gaze_lead=neck-hip
    a.arms_turn=(rib-hip)*.828
    d.steer=np.sin(.5*abs(d.curve))
    effort=q.lean*d.load
    forward=.235+.086*d.fast+.157*smoother(u,-.1,.354)-.188*d.sharp*np.exp(-.5*((u+.336)/.203)**2)
    sideways=(.128+.16*d.fast)*d.steer*np.exp(-.5*((u+.087)/.266)**2)
    d.forward=mix(forward,response('forward'),.742*q.learn)*(.86+.223*q.lean)*(.76+.282*d.fast)
    d.lateral=mix(sideways,response('lateral'),.674*q.learn)*r*effort*1.087
    d.incline=limit(.422*d.forward,.018,.318,.01)
    d.roll=-.644*d.lateral
    d.dip=(.036+.061*d.sharp+.052*d.fast)*np.exp(-.5*((u+.113)/.227)**2)
    d.dip=mix(d.dip,response('drop'),q.learn*.689)*q.drive
    d.center=q.before+.5*q.pause
    a.arm_bank=d.lateral*.687*d.body
    a.events=[['降重心',d.center-.382],['支撑脚着地',d.center-.198],['变向',d.center],['再加速',d.center+.381]]
def create(q,model=None):
    if isinstance(q,dict):q=Redirect(**q)
    profile=turn_parameters(q,learned() if model is None else model)
    t=TravelPulse(q,profile)
    align_clock(t)
    return t
