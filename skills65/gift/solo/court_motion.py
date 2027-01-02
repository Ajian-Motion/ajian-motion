"""Single-person dribble. The new predictor drives the upper body on the existing gait.
Everything in this module is pure inference. No recordings, project paths or frame indices.
"""
from dataclasses import dataclass
from types import SimpleNamespace as Record
from pathlib import Path
import sys, numpy as np
from am import (mv,ry,xyz,tr,unit,dot,cross,angle,blend,body12,reach12,brace12,expv,
                fixq,rotvec,align,Rigid)
from am import (V,PI,EX,EY,EZ,RAD,HZ,T,L,par,smooth,smoother,mix,length,generate,clock,vec,arr,fk)
from assembly import Stage,canvas_ball,CLAY
from control import Actor,phase
from stepbeat import rhythm
import court_field as net
from scipy.ndimage import gaussian_filter1d
from scipy.signal import find_peaks
from scipy.interpolate import PchipInterpolator
def filt(x,d):return gaussian_filter1d(x,np.maximum(.001,d*HZ),axis=0,mode='nearest')
def sat(x,d):return np.tanh(x/d)*d
def target_frame(a,B):
    upper=(a.at(7)+a.at(33))*.5
    return mv(tr(B),upper-a.root),mv(tr(B),a.at(33)-a.at(7))
def wrap(a):
    return np.arctan2(np.sin(a),np.cos(a))
def norm(x):return np.linalg.norm(x,axis=-1)
def degree(a,b):
    return np.arccos(np.clip(dot(unit(a),unit(b)),-1.,1.))/RAD
@dataclass
class Request:
    speed:float=1.39
    hand:int=1
    seconds:float=5.617
    headings:tuple=()
    speeds:tuple=()
    tempo:float=1.
    seed:int=341
    lead:float=.12
    life:float=.923
    radius:float=.106
    version:str='D_multi'
    expert:str='court'
    variation:float=.0
    pad:bool=False
    attention:float=.0
    match:float=.0
    torso:float=.85
    partner_arm:float=.794
    space:float=1.
    foreturn:float=.12
    support:float=.47
    extension:float=1.42
    avoid:float=1.
    arc:float=.358
    traction:float=.322
    arc_lift:float=.0
    def check(self):
        if not 0.<=self.variation<=1.:raise ValueError('invalid stride variation')
        if self.variation and self.expert not in ('court','court_route'):raise ValueError('variation is supported only by the court expert')
        if not .0<=self.arc_lift<=1.:raise ValueError('arc_lift must be a normalized height intent')
        if self.hand not in (-1,1):raise ValueError('hand must be -1 or 1')
        if not .082<=self.radius<=.118:raise ValueError('ball radius in metres')
        if not 1.4<=self.seconds<=55:raise ValueError('duration 1.4 .. 55 seconds')
        if not .83<=self.tempo<=1.18:raise ValueError('unsupported tempo')
        if any(not .79<=float(v)<=4.15 for v in [self.speed]+[a[1]for a in self.speeds]):raise ValueError('speed outside measured band')
        if not (0<=self.attention<=1. and 0<=self.match<=1.):raise ValueError('body gains are fractions')
        if not (0<=self.torso<=1. and 0<=self.partner_arm<=1.):raise ValueError('weight')
        if self.version not in ('C','D_multi'):raise ValueError('base')
        return self
def locomote(spec,margin=2.):
    spec.check();k=int(round(margin*HZ))
    def shift(values):return tuple((t+k/HZ,y)for t,y in values)
    cfg=dict(seconds=spec.seconds+2*k/HZ,speed=spec.speed,seed=spec.seed,gait='mix'if spec.speeds else 'walk' if spec.speed<2.02 else 'run',
             version=spec.version,tempo=spec.tempo,arm=.878,life=spec.life,
             phase=spec.lead,angles=shift(spec.headings),speeds=shift(spec.speeds))
    # Pad at both ends so contact solving does not start at the edge of a cycle.
    body,ts=generate('walk',True,**cfg)
    a=Actor(body)
    yaw=ts.heading[ts.window].copy();speed=ts.v[ts.window].copy()
    B=ry(yaw)
    lead=spec.hand*dot(a.at(85)-a.at(71),B[:,:,2])
    g=rhythm(a.t,lead)
    cadence=filt(g.hz,.197)
    omega=np.gradient(yaw)*HZ*spec.hand
    accel=np.gradient(speed)*HZ
    x=np.column_stack([g.phase,speed,cadence,filt(omega,.105),filt(accel,.134)])
    return Record(actor=a,trace=ts,base=body,theta=yaw,basis=B,features=x,
              start=k,end=k+1+int(round(spec.seconds*HZ)),cycles=g,request=spec)
def torso_move(d):
    a,control,s,B=d.actor,d.ctrl,d.request.hand,d.basis
    center,right=target_frame(a,B)
    old=np.arctan2(center[:,2],center[:,1])
    twist=np.arctan2(-right[:,2],right[:,0])
    roll=np.arctan2(right[:,1],norm(right[:,[0,2]]))
    new_p=control.bend
    dp=sat(new_p-old,.36)
    dt=sat(wrap(control.twist*s-twist),.55)
    dr=sat((control.roll*.68-control.side*.32)*s-roll,.203)
    gain=d.request.torso
    # Learn how much knee flexion remains in a dribbling gait. Filter out
    # the ankle crossing before it can produce an extra dip in the hips.
    scale=length(L[85])+length(L[84])
    h=a.root[:,1]-np.minimum(a.at(71)[:,1],a.at(85)[:,1])
    gap=filt(h-control.height*scale,.12)
    shift=sat(gap,.061)*d.request.support
    d.balance=shift
    if d.request.support>0:
        side=filt(control.side*s,.118)
        a.support(down=shift,pitch=filt(dp,.068)*gain*.44/RAD,
                  roll=-sat(side,.168)*gain*.25/RAD,
                  side=sat(side,.21)*.055,heading=d.theta/RAD)
    x=a.heading
    a.heading=d.theta.copy()
    angles=filt(np.column_stack([dp*d.request.extension,dt,dr]),.034)*gain/RAD
    a.torso(*angles.T,head_retain=.704)
    if d.request.match and d.request.expert!='rule':
        # Shoulder and spine geometry differ between bodies. Check the result
        # after acting on the rig instead of applying a second absolute bend.
        chest,span=target_frame(a,B)
        dp=control.bend-np.arctan2(chest[:,2],chest[:,1])
        roll=np.arctan2(span[:,1],norm(span[:,[0,2]]))
        theta=np.arctan2(-span[:,2],span[:,0])
        twist=wrap(control.twist*s-theta)
        dr=control.roll*s-roll
        adjust=filt(np.column_stack([sat(dp,.158)*1.85,sat(twist,.206)*.59,sat(dr,.126)*.81]),.063)
        a.torso(*(adjust.T/RAD*d.request.match*gain),head_retain=.68)
    a.heading=x
    d.torso=angles
def solve_arm(up,lo,bend):
    # The two predicted directions determine the plane. Recover the learned
    # flexion so that averaging directions does not collapse a bent arm.
    pole=lo-up*dot(up,lo)[:,None]
    m=norm(pole)
    q=unit(pole)
    mix=np.arctan2(m,dot(up,lo))
    w=.748*smoother(m,.074,.178)
    flex=np.clip((1.-w)*mix+w*bend,.107,2.471)
    return up,unit(up*np.cos(flex)[:,None]+q*np.sin(flex)[:,None])
def arm_response(d,side):
    a,ctrl,s,B=d.actor,d.ctrl,d.request.hand,d.basis
    main=side==s
    j=33 if side>0 else 7
    r=a.r
    sh=ctrl.active if main else ctrl.free
    mirror=np.array([s,1.,1.])
    gain=1. if main else d.request.partner_arm
    old=[mv(tr(B),unit(mv(r[k],L[k+1])))for k in [j,j+1]]
    high=sh.up*mirror;low=sh.fore*mirror
    u=unit(filt(high,.021 if main else .028));v=unit(filt(low,.021 if main else .028))
    up,lo=solve_arm(u,v,sh.flex)
    if main:
        # Rotate the entire bent arm out of the running lane, retaining elbow flexion
        # and permitting continuous wrist excursion. Weight by prop radius and reach.
        R=d.request
        displacement=up*length(L[j+1])+lo*length(L[j+2])
        out=mv(tr(B),a.at(j)-a.root)
        offset=(out[:,0]+displacement[:,0])*s
        # Preserve the difference between an extended stance and a high bounce.
        u=R.space*filt(np.clip(.301+1.21*(R.radius-.106)+.34*(offset-.186)-offset,.0,.209),.089)
        u+=getattr(d,'reserve',.0)
        spread=np.clip(displacement[:,0]*s+u,.0,.767*norm(displacement))
        forward=np.clip(R.foreturn*norm(displacement),-.05,.07)
        aim=unit(V(a.z,displacement[:,1],displacement[:,2]+forward))
        reach=spread[:,None]*s*EX+aim*np.sqrt(np.maximum(.0001,norm(displacement)**2-spread**2))[:,None]
        delta=align(displacement,reach)
        up=mv(delta,up);lo=mv(delta,lo)
    before=r[j+1]
    for k,target,cur in ((j,up,old[0]),(j+1,lo,old[1])):
        ray=unit(cur*(1.-gain)+target*gain)
        r[k]=align(mv(B,cur),mv(B,ray))@r[k]
    if not main:
        r[j+2]=r[j+1]@tr(before)@r[j+2]
        return
    d.fore=lo
def palm_move(d):
    a,side,B=d.actor,d.request.hand,d.basis
    wrist=35 if side>0 else 9
    fore=a.at(wrist)-a.at(wrist-1)
    v=filt(np.gradient(a.at(wrist)[:,1],axis=0)*HZ,.041)
    lateral=filt(np.gradient(dot(a.at(wrist)-a.root,B[:,:,0]))*HZ,.062)
    angle=np.arctan2(-d.fore[:,1],np.maximum(.15,d.fore[:,2]))
    drop=np.tanh(-v/1.21)
    # Press through the fingers on the way down and soften at the return.
    pitch=np.clip(angle*.667+.089+.137*drop,-.24,1.14)
    sweep=-.031*side+.27*sat(d.fore[:,0],.56)+.08*np.tanh(lateral/.473)
    R=B@xyz(0.,sweep,0.)@xyz(pitch,0.,0.)@xyz(0.,0.,side*-.144)
    ideal=brace12.flat_palm(side,mv(R,EZ),mv(R,-EY))
    hand=reach12.wrist_cap(side,unit(fore),ideal,.491,.713,.236)
    a.r[wrist]=hand
    taper=.17+.058*drop+.026*np.cos(2.*PI*d.features[:,0])
    frame=brace12.support_plane(side)
    if d.request.pad:
        from court_pad import touch
        d.palm,d.normal=touch(d,hand,drop)
    else:
        body12.fingers(a.r,wrist,side,taper)
        d.palm=a.at(wrist)+mv(hand,frame.origin)
        d.normal=mv(hand,frame.frame[:,2])
    d.finger=mv(hand,frame.frame[:,0])
    d.wrist=wrist
def focus_path(d):
    """Aim in relation to the route. A later glance is a separate event."""
    spec=d.request
    if spec.attention==0.:return
    a=d.actor
    def angle_of(v):
        local=mv(tr(d.basis),v)
        return np.column_stack([-np.arcsin(local[:,1].clip(-1.,1.)),np.arctan2(local[:,0],local[:,2])])
    prev=angle_of(mv(a.r[5],EZ))
    dest=(net.facing(d.features,spec.arc_lift,spec.expert)+getattr(d,'vision_shift',0.))*np.array([1.,spec.hand])
    gap=filt(wrap(dest-prev),.067)
    gap=np.hstack([sat(gap[:,:1],.447),sat(gap[:,1:],.573)])
    # Head and neck share the remaining offset. Preserve incidental motion.
    weight=spec.attention
    for k,w in ((4,.354),(5,1.)):
        q=gap*w*weight
        D=d.basis@xyz(q[:,0],q[:,1],0.)@tr(d.basis)
        a.r[k]=D@a.r[k]
    d.facing=Record(before=prev,requested=dest,after=angle_of(mv(a.r[5],EZ)))
def simple_stroke(d):
    """No specialist weights. A basic beat and elbow pump for an ablation."""
    s=d.request.hand;B=d.basis;a=d.actor
    phi=2.*PI*(d.features[:,0]-.22)
    pulse=.5+.5*np.cos(phi)
    # A push is followed by a slight forward sweep as the elbow opens.
    rise=-.272-.118*pulse+.193*np.sin(phi)
    flex=.425+1.27*pulse
    forward=rise+flex
    high=unit(V(.214,-np.cos(rise),np.sin(rise)))
    lo=unit(V(.32,-np.cos(forward),np.sin(forward)))
    j=7 if s>0 else 33
    arm=[unit(mv(tr(B),a.at(k+1)-a.at(k)))*np.array([s,1.,1.])for k in (j,j+1)]
    center,side=target_frame(a,B)
    p=np.arctan2(center[:,2],center[:,1])
    yaw=np.arctan2(-side[:,2],side[:,0])
    roll=np.arctan2(side[:,1],norm(side[:,[0,2]]))
    height=(a.root[:,1]-np.minimum(a.at(71)[:,1],a.at(85)[:,1]))/(length(L[84])+length(L[85]))
    return Record(bend=p+.061-.014*pulse,side=np.zeros(a.n),twist=yaw*s,
                  roll=roll*s-.046,head_pitch=np.zeros(a.n),head_side=np.zeros(a.n),height=height-.019,
                  active=Record(up=high,fore=lo,flex=flex),
                  free=Record(up=arm[0],fore=arm[1],flex=angle(*arm)))
def animate(spec):
    d=locomote(spec)
    if spec.expert=='rule' and spec.arc_lift:raise ValueError('arc_lift is only available with court')
    if spec.variation:
        from beat_variation import predict
        d.ctrl=predict(d)
    else:
        d.ctrl=simple_stroke(d) if spec.expert=='rule'else net.stroke(d.features,spec.expert,spec.arc_lift)
    torso_move(d)
    focus_path(d)
    for s in (spec.hand,-spec.hand):arm_response(d,s)
    palm_move(d)
    return d
