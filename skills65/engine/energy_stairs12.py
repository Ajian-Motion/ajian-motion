"""Whole-body approach/exit over stair supports. Corridor motion travels
on an unconstrained speed curve, while the risers impose the next contacts."""
from stairs12 import *
from kin12 import pitch,EX,angle,set_world_parent,expv
from free_terrain12 import adjust,FreeTerrain
from dataclasses import asdict
from rush12 import template
@lru_cache(1)
def flown():
    with np.load(model_folder()/'M7/run-carriage.npz',allow_pickle=False)as f:return dict(f)
def make_plan(p,speed,amount):
    g=stair_plan(p)
    k=g['k'];n=g['n'];phase=g['times'];width=g['wide']
    # Work from the nearest unconstrained footfall outward. Neither
    # advancing nor returning speed may shift an anchor on a fixed riser.
    incoming=1.-smoother(k,-3.04,.27)
    leaving=smoother(k,n+.03,n+3.44)
    amount_in=.784+.216*smoother(k,-p.before-.43,-p.before+1.72)
    amount_out=(.917+.083*smoother(k,n+2.,n+3.83))
    flat=(incoming+leaving)*amount
    intent=amount_in*incoming+amount_out*leaving
    v=mix(p.speed,np.clip(speed*intent,p.speed*.935,5.26),flat)
    dt=np.diff(phase,prepend=phase[0]-(phase[1]-phase[0]))
    beat=60./np.interp(v,[2.4,3.4,4.2,5.,5.6],[174.,192.,204.,211.,220.])
    stride=beat*v
    durations=mix(dt,beat,flat)
    adjustby=mix(width,stride,flat)-width
    adjustby[k==0]=np.clip(adjustby[k==0],-.034,.023)
    adjustby[(k>0)&(k<=n)]=0.
    delta=np.cumsum(adjustby);delta-=delta[k==0][0]
    newtime=np.cumsum(durations)
    newtime-=newtime[k==-p.before][0]
    for name in ('center','anchor'):g[name][:,2]+=delta
    g['wide']+=adjustby
    g['world'].path=g['center'][(k>=-p.before)&(k<=n+p.after)]
    g['times']=newtime;g['total']=float(newtime[k==n+p.after][0])
    g['at_time']=.5*(durations+np.roll(durations,-1))
    return g
class FlightEnergy(StairTime):
    def __init__(self,p,speed,force):
        self.force=force;self.speed=speed
        self.schedule=make_plan(p,speed,force)
        self.surface=self.schedule['world']
        Timeline.__init__(self,replace(p,seconds=self.schedule['total']))
    def angular(self,t):
        super().angular(t)
        self.pace_v=limit(self.v,1.795,5.56,.063)
    def phase_profile(self):
        super().phase_profile()
        tune(self)
def learned(a):
    m=flown();p=a.p;up=a.surface.sign>0
    h=m['beta'][int(up)]
    length0=p.tread*p.skip
    tau=1./np.maximum(a.passRate,.5)
    x=np.column_stack([a.one,a.one*np.clip((length0-.46)/.20,-1.3,1.3),np.clip((tau-.26)/.059,-1.4,1.5)])
    seed=np.random.default_rng(p.seed+836)
    phi=(a.passClock+(0. if p.left_lead else 1.))*.5
    phi+=.0084*time_noise(phi,seed,1.068,.91)*p.life
    g=harmonics(phi,3)
    y=np.einsum('nj,ni,ijk->nk',g,x,h)
    return dict(zip(m['keys'].tolist(),y.T))
def tune(a):
    p=a.p;y=a.y;hz=p.hz;up=a.surface.sign>0
    grade=a.surround
    v=a.pace_v
    # Use the same stride phase as the ankle plan. Power decays before
    # an uphill plant and grows after the first step back on the flat.
    exert=.77+.33*p.effort
    drive=(1.-smooth(a.shift(grade,.068),.074*hz))*ease(v,2.39,4.37)*a.force
    powered=template(np.clip(v,3.584,5.26),1.189+.22*drive,a.phi)
    g=learned(a);a.postureFlight=g
    step=smooth(a.shift(grade,.061),.084*hz)
    strength=p.response*step
    upshift=.557 if up else .69
    env=np.random.default_rng(p.seed+7038)
    wave=time_noise(a.t,env,.627,.055)*p.life
    u=np.tanh(smooth(np.gradient(v,a.t),.164*hz)*.387)
    def adjust(data,key,to,weight):
        data[key]=mix(data[key],to,weight)
    # Lean and recenter act on the body before the arm solver, not on the
    # wrist. Use smooth velocity changes rather than independent segments.
    for name,k,av in [('chest_yaw','shoulder',.547),('chest_roll','lateral',.61),('hip_yaw','hip',.288),('hip_roll','pelvis',.245)]:
        b=powered[name]
        delta=g[k]
        if k=='lateral':delta=delta*1.52
        if k=='shoulder':delta=delta*1.26
        adjust(y,name,delta,strength*av)
        adjust(y,name,b,drive*.616)
    amp=limit(powered['pitch'],.271,.61,.036)
    tilt=y['pitch']*.73+.031+a.extra_lean
    stepTilt=limit(g['spine'],.261 if up else .147,.477 if up else .347,.032)
    new=mix(tilt,stepTilt,.532*strength)
    new=mix(new,amp+.047*u+.212*wave,.866*drive)
    a.extra_lean+=new-tilt
    hp=.104+a.add_hip_pitch
    a.add_hip_pitch+=.67*(new-tilt)
    a.eyes=mix(a.eyes,.882*limit(g['eye'],.152,.522),.366*strength)
    a.eyes=mix(a.eyes,.13+.041*u,.584*drive)
    a.gaze_lead+=strength*.247*g['look']
    # Return the free shoulder just after load acceptance. Preserve a
    # small asymmetry, changing over several steps rather than every frame.
    for s,name in [(-1,'l_'),(1,'r_')]:
        move=.13*s*np.sin(.413+a.t*1.741+p.seed*.731)+wave*.816
        for word,weight in [('up_arm',.758),('fore',.795),('out_arm',.686),('out_fore',.752)]:
            k=name+word
            src=g[k];sprint=powered[k]
            if word in ('up_arm','fore'):
                avg=smooth(src,hz*.193)
                swing=src-avg
                src=avg+(.958+move-.072*(not up))*swing
                if not up:
                    angle0=.104 if word=='fore'else -.081
                    src+=angle0+.096*np.sin(2.*PI*a.phi+.277)*s
                pivot=-.751 if word=='up_arm'else .693
                sprint=pivot+(sprint-pivot)*(.879+move*.331)
            elif word=='out_fore':
                src=mix(src,src-.112*ease(g[name+'fore'],.45,1.67),.747)
            adjust(y,k,src,strength*weight)
            adjust(y,k,sprint,drive*(.833 if word!='out_arm'else .637))
        # Level running also needs active knee flexion, otherwise a fast
        # pace with a long heel swing reads as a sped-up slow jog.
        for word in ['knee','ay','az','alpha','hip_knee']:
            k=name+word
            goal=powered[k]
            if word=='ay':goal=goal-.138*(powered['base']-.82)/LEG
            adjust(y,k,goal,drive*(.554 if word=='knee'else .387))
    a.rapid=drive
def fast_frame(p,speed,power,posture,cmd=None):
    if hasattr(cmd,'runout'):
        from landing12 import CompactEnergy
        a=CompactEnergy(p,speed,power,cmd)
    else:a=FlightEnergy(p,speed,power)
    if hasattr(cmd,"brake"):
        from staggered12 import respond_power
        respond_power(a,cmd)
    feet=[stair_foot(a,s)for s in (-1,1)]
    if hasattr(cmd,'runout'):
        from landing12 import light_steps
        light_steps(a,feet)
    r=stair_legs(a,feet);a.arm_guard=guard_shin
    if hasattr(cmd,'runout'):
        from landing12 import accept_load
        accept_load(a,feet,r)
    torso(a,r);arms(a,r)
    a.world=r
    if posture:adjust(a,FreeTerrain(asdict(p),response=posture*.838))
    # Relax the neck separately on the flat sprint where earlier
    # programs had forced the head above an extended ribcage.
    power=a.rapid
    chest=mv(tr(a.R)@r[3],EY);neck=mv(tr(a.R)@r[4],EY)
    pitch0=np.arctan2(neck[:,2],neck[:,1]);bend=np.arctan2(chest[:,2],chest[:,1])
    uncurl=limit(bend+.066,.128,.717,.03)
    r[4]=a.R@xyz((uncurl-pitch0)*power*.88)@tr(a.R)@r[4]
    a.world=r
    if hasattr(cmd,'runout'):
        from landing12 import linked_upper
        linked_upper(a,r)
    x=fixq(from_world(a.root,r)[a.window].copy())
    assert np.isfinite(x).all()
    return x,a

