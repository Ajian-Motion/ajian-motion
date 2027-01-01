"""M6 | travel over an analytic height field, including off-center tracks.
The path can change direction. Measured terrain deltas are added to the
actor's own level gait. No reference or animation lookup at inference.
"""
from phase12 import *
from kin12 import smoother,EX,EY,EZ
from dataclasses import replace
from surface12 import Surface,angles,need_y,foot_slope
from hill_model12 import response
from feet12 import foot_plan,rocker,straight_hip,solve_legs,vertical
from couple12 import joint_solve
from body12 import torso,arms

@dataclass
class Hike(Walk):
    distance:float=6.8
    speed:float=1.05
    version:str='D_multi'
    profile:tuple=((0.,0.),(1.1,0.),(4.53,.725),(5.3,.78),(6.8,.78))
    camber:tuple=()
    lane:tuple=()
    speeds:tuple=()    # normalized distance, pace
    ridges:tuple=()
    rough:float=0.
    footing:float=1.
    adaptive:float=1.
    caution:float=.67
    coordination:float=1.
    energy:float=1.
    arms_in:float=.0
    descend:float=1.
    def closed(self):
        super().closed()
        assert self.gait=='walk' and not self.burst and not self.angles
        assert 1.8<=self.distance<55. and .348<=self.speed<=1.98
        assert .0<=self.rough<=.126 and .0<=self.footing<=1. and .0<=self.adaptive<=1.3
        assert 0.<=self.coordination<=1.28 and 0.<=self.descend<=1.
        assert 0.<=self.caution<=1. and .0<=self.arms_in<=1.
        return self

def timetable(p,world):
    z=np.linspace(-5.,p.distance+5.,int((10.+p.distance)*103)+1)
    x=world.center(z)
    h=np.arctan(np.gradient(x,z))
    # Grade is evaluated on opposite sides of a step, not at a single pebble.
    sy=world(x,z)
    slope=np.gradient(smooth(sy,23.),z)
    speed=interpolate(z/p.distance,p.speeds,p.speed)
    if min(speed)<.343 or max(speed)>1.99:raise ValueError('invalid hike speed')
    ti=integrate(1./(np.cos(h)*speed),z)
    ti-=np.interp(0.,z,ti)
    end=np.interp(p.distance,z,ti)
    return end,z,ti,h,speed
class HikeTime(Timeline):
    def __init__(self,p):
        self.surface=Surface(p)
        self.guide=timetable(p,self.surface)
        super().__init__(replace(p,seconds=self.guide[0]))
    def angular(self,t):
        dur,z,times,h,speed=self.guide
        self.v=np.interp(t,times,speed)
        self.pace_v=v=self.v.copy()
        z=np.interp(t,times,z)
        self.path=V(self.surface.center(z),0,z)
        self.s=integrate(v,t);self.s-=self.s[self.pad]
        self.heading=smooth(np.interp(t,times,h),self.p.hz*.064)
        self.heading_speed=np.gradient(self.heading,t)
        self.heading_slow=smooth(self.heading,.082*self.p.hz)
        f=self.surface;dc=.34+.22*ease(self.v,.6,1.42)
        direction=mv(ry(self.heading),EZ)
        ahead=self.path+dc[:,None]*direction
        back=self.path-dc[:,None]*direction
        grade=smooth((f.points(ahead)-f.points(back))/(2*dc),.12*self.p.hz)
        camber=f.local(self.path,self.heading,.12)[1]
        floor=f.points(self.path)
        scale=np.sqrt(smooth((floor-smooth(floor,.208*self.p.hz))**2,.158*self.p.hz))
        self.baseGrade=grade
        self.cross=smooth(camber,.147*self.p.hz)
        self.care=ease(smooth(abs(grade),.133*self.p.hz)*.54+abs(self.cross)*.17+scale*4.,.01,.206)
    def phase_profile(self):
        p=self.p;t=self.t
        self.runs=self.q0.copy()
        grade=self.baseGrade
        speed=self.v
        model=phase_model(False)
        tempo=model.tempo(np.clip(speed,*model.v[[0,-1]]))
        # Towards very low walking speeds, measured sources still use short steps.
        pace=35.+56.*speed
        d0=mix(tempo,pace,.64*(1-ease(speed,.35,.85)))
        dv=response(speed,grade,self.q0,arm=35.+53.*p.arms_in)
        step=speed*60./d0
        d1=step+limit(dv['step']*LEG,-.19,.058,.010)
        predicted=speed/np.maximum(.269,d1)
        raised=mix(predicted,d0/60.+dv['freq'],.38)
        raised=limit(raised,1.11+.14*ease(speed,.41,1.),2.23,.064)
        onset=ease(abs(grade)+abs(self.cross)*.44,.012,.109)
        cadence=mix(d0,raised*60.,p.adaptive*onset)
        jitter=time_noise(t,self.seed,1.383,.014)+time_noise(t,self.seed,2.,.009)
        c=smooth(cadence,.184*p.hz)
        self.c0=c
        self.cad=c*p.tempo*(1+p.life*jitter)
        clk=integrate(self.cad/120,t)
        self.phi=clk-clk[self.pad]+p.phase+(.5 if p.left_lead else 0.)
        self.decode()
        from steer12 import learned_turn
        learned_turn(self)
        self.ratio=limit(self.ratio,.46,1.118,.012)
        self.step_clock=self.phi*2.
        self.support,self.terrain=locations(self)
        adapt(self)
        if self.p.coordination and self.p.adaptive:
            from hill_model12 import coordinate,energy
            coordinate(self)
            if self.p.energy:energy(self)
        # Measured descent clips include a large share of full-height risers.
        # The loaded knee and hip height explain part of the same response.
        # On a continuous downhill floor compensate once, with a full stride
        # of context so the change never becomes a new heel strike.
        self.down=smooth(ease(-smooth(self.baseGrade,.189*self.p.hz),.133,.307)*self.care,.098*self.p.hz)*p.descend*p.adaptive
        self.unload=limit(wave(self,self.terrain['knee'])*RAD,.0,.537,.026)*self.down
        self.bias=self.bias*(1.-.956*self.down)
        for side in ['l_','r_']:
            g=self.down*p.coordination
            self.y[side+'up_arm']+=g*.144
            self.y[side+'fore']+=g*.083
            self.y[side+'out_arm']-=g*.023

def locations(a):
    w=a.surface;p=a.p;u=a.step_clock;t=a.t
    # Integer event 0 is the actor's right foot; .356 of a step later its
    # pressure is near mid-stance. Supports are shared by adjacent swings.
    ids=np.arange(int(np.floor(u[0]))-3,int(np.ceil(u[-1]))+4)
    s=1.-2.*(ids%2)
    t0=np.interp(ids+.356,u,t);travel=sample(t,a.path,t0)
    yaw=sample(t,a.h,t0)
    raw=np.zeros_like(travel)
    heading=np.empty_like(yaw)
    shoes={}
    for side in (-1,1):
        f=shoes[side]=foot_plan(a,side)
        take=s==side
        raw[take]=sample(t,f['anchor'],t0[take])
        heading[take]=sample(t,f['yaw'],t0[take])
    raw[:,1]=0.
    target=raw.copy()
    # Sample around the proposed spot. A bounded displacement only affects
    # the moving leg; the following support uses this same chosen anchor.
    choices=np.array([[0.,0.],[.047,.0],[-.026,0.],[.091,.0],[.04,.073],[.025,-.078],
                      [-.013,.074],[-.012,-.057],[.087,.057],[.076,-.046],[0.,.04],[0.,-.04]])
    spread=sample(t,a.care,t0)
    sh=V(s[:,None]*(choices[None,:,0]+.022*spread[:,None]),0.,choices[None,:,1])
    candidates=raw[:,None,:]+mv(ry(yaw)[:,None],sh)
    px=candidates[:,:,0];pz=candidates[:,:,2]
    dz,dx,err=foot_slope(w,px,pz,heading[:,None])
    def sq(x):return x*x
    scores=.69*sq((choices[:,0])/ .082)+.42*sq(choices[:,1]/.075)
    loss=scores+1.19*sq(np.maximum(.0,abs(dx)-.142)/.203)+.72*sq(np.maximum(.0,abs(dz)-.24)/.239)+sq(err/.0094)
    vote=np.exp(-(loss-np.min(loss,axis=1)[:,None])/.185)
    vote=vote/vote.sum(1,keepdims=True)
    shift=mv(ry(yaw),np.einsum('kn,knz->kz',vote,sh))
    target=raw+shift*(p.footing*p.adaptive)
    level=w.points(target)
    pitch,roll,err=angles(w,target,heading)
    left=np.roll(target,1,axis=0)
    right=np.roll(target,-1,axis=0)
    prior=length(flat(target-left));nxt=length(flat(right-target))
    total=length(flat(right-left))
    first=(level-np.roll(level,1))/np.maximum(.112,prior)
    last=(np.roll(level,-1)-level)/np.maximum(.112,nxt)
    g=(np.roll(level,-1)-np.roll(level,1))/np.maximum(.237,total)
    alt=(level-np.roll(level,1)-(np.roll(level,-1)-np.roll(level,1))*prior/np.maximum(.12,prior+nxt))/LEG
    turn=(np.roll(yaw,-1)-np.roll(yaw,1))*s
    v=sample(t,a.v,t0)
    out=response(v,g,alt,turn,35.+53.*p.arms_in)
    # Degenerate padded steps have no definition of rise or fall.
    for key in out:
        out[key][total<.38]=0.
        out[key]*=p.adaptive
    a.flatFeet=shoes
    support=dict(id=ids,side=s,origin=raw,target=target,heading=heading,time=t0,level=level,pitch=pitch,roll=roll,err=err,
                  g=g,high=alt,first=first,last=last,turn=turn,spread=spread,area=prior)
    return support,out
def wave(a,v,advance=0.,scale=.078):
    return smooth(sample(a.support['id']+.356,v,a.step_clock+advance),scale*a.p.hz)
def adapt(a):
    s=a.support;fields=a.terrain;v=a.v;u=a.step_clock;hz=a.p.hz;p=a.p
    section=lambda key:wave(a,fields[key])
    f=lambda key:wave(a,fields[key]*s['side'])
    z=wave(a,s['level'])
    # Follow the support plane even through a ridge. The pelvis is not
    # vertically locked to the interpolated center of the mesh.
    y=smooth(a.surface.points(a.path),hz*.129)
    a.groundY=.38*y+.62*z
    q=a.care*p.adaptive
    context=wave(a,s['g'],.41,.114)
    lean=mix(smooth(section('lean0'),.169*hz),wave(a,fields['ahead'],.36,.131),.29)
    amt=limit(lean,-7.,18.,.46)
    tilt=(.83*amt+1.75*q)*RAD
    a.add_hip_pitch=a.add_hip_pitch+.58*tilt-.092*ease(-context,.041,.36)*p.adaptive
    a.extra_lean=a.extra_lean+tilt
    a.extra_roll=a.extra_roll+f('pelvis')*RAD*.64
    a.pose_lead=a.pose_lead+f('twist')*RAD*.50
    a.tilt_corr=a.tilt_corr+f('shoulder')*RAD*.58
    a.extra_side=a.extra_side+f('side')*RAD*.74
    a.sway=a.sway+f('hipSide')*LEG*.43
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))
    a.bias=a.bias+limit(section('hipKinematic')*LEG,-.085,.027,.005)*.40
    a.eyes=a.eyes+(q*.079+limit(wave(a,fields['neck'],.69,.136),-6.,16.,1.)*.6*RAD)
    a.y['chest_yaw']=a.y['chest_yaw']*(1.+.089*q)
    # Only apply a bounded *change* in arm motion. DS2 supports include
    # separate hidden hand tasks whose mean poses are inappropriate here.
    for side in (-1,1):
        i='r_'if side>0 else'l_'
        diff=limit(section('pump')*RAD,-.117,.273,.016)
        arm=a.y[i+'up_arm']
        swing=(arm+.10)
        energy=p.caution*q
        a.y[i+'up_arm']=arm+.208*swing*diff-.33*tilt-.066*energy
        a.y[i+'fore']=a.y[i+'fore']+.168*energy-.17*tilt
        ground=wave(a,s['high']*s['side'],.23,.151)
        out=section('armSpan')*.32+energy*.042+np.tanh(side*ground*7.7)*.038*p.adaptive
        a.y[i+'out_arm']=a.y[i+'out_arm']+out
        a.y[i+'out_fore']=a.y[i+'out_fore']+out*.68


def lifted_foot(a,s):
    f=a.flatFeet[s];u=a.step_clock
    off=.0 if s>0 else 1.
    current=2.*np.floor((u-off)*.5-.17)+off
    idx=(current-a.support['id'][0]).astype(int)
    w=(u-current)*.5
    # Before and after heel contact use exactly the same planted position.
    free=ease(w,.505,.635)*(1.-ease(w,.903,1.006))
    landing=ease(w,.473,.99)
    swing=idx+1
    grp=a.support
    change=grp['target']-grp['origin']
    shift=mix(change[idx],change[idx+2],landing[:,None])
    pitch=mix(grp['pitch'][idx],grp['pitch'][idx+2],landing)
    roll=mix(grp['roll'][idx],grp['roll'][idx+2],landing)
    swingfocus=ease(w,.498,.747)*(1.-ease(w,.78,.997))
    d=a.terrain
    hp=d['clearance'][swing]*LEG
    kp=d['freeKnee'][swing]*RAD
    a0,b=f['p'],f['toe']
    # Follow the foot plane through roll-off. At the apex the ankle is
    # free and the next foot pose need not match the departing slope.
    p=a0+pitch*(.92-.792*swingfocus)
    b=b+pitch*(.945-.767*swingfocus)
    roll=roll*(1.-.82*swingfocus)
    y0,z0=rocker(a0,f['toe'])
    h,z=rocker(p,b)
    ang=f['yaw']
    ank=f['ank']+shift+mv(ry(ang),V(0,0,z-z0))
    front=grp['target'][idx];next1=grp['target'][idx+2]
    chord=next1-front
    ratio=np.clip(dot(ank-front,chord)/np.maximum(.04,dot(chord,chord)),0.,1.)
    alt=mix(grp['level'][idx],grp['level'][idx+2],ratio)
    rise=grp['level'][idx+2]-grp['level'][idx]
    sole=need_y(a.surface,ank,ang,p,b,roll)
    groundAt=sole-h
    # An early apex over a descending step is not the mirror image of an
    # ascent. Fit the time and the height of the moving ankle separately.
    peak=np.clip(.697+.137*d['apex'][swing]+.043*ease(rise,.0,.15),.651,.798)
    mid=(w-peak)/np.where(w<peak,np.maximum(peak-.50,.10),np.maximum(1.006-peak,.124))
    bell=np.cos(np.clip(mid,-1.,1.)*PI*.5)**2
    hpos=limit(.70*hp+.008*ease(abs(rise),.015,.22),-.025,.136,.004)
    hneg=limit(.38*d['toe'][swing]*LEG,-.025,.071,.003)
    extra=(.714*hpos+.286*hneg)*bell
    key0=grp['high'][swing]
    # On a crest the moving foot must also clear the terrain underneath
    # it. Do not reproduce every ripple with a high frequency shift.
    relative=alt-groundAt
    loft=f['lift']+extra+relative*free
    margin=(.021+.025*a.care)*free
    loft+=.005*np.logaddexp(0.,(margin-loft)/.005)*free
    loft=smooth(loft,.022*a.p.hz)
    ank[:,1]=sole-a.groundY+loft
    f['ank']=smooth(ank,.012*a.p.hz)
    f['p']=p;f['toe']=b
    f['floor']=h
    f['lift']=loft
    f['y_under']=groundAt-a.groundY
    f['explicit']=free*.71
    f['relative_pitch']=a0
    f['roughness']=ease(abs(pitch)+abs(roll)+a.care*.06,.0,.135)
    f['gradient']=-np.tan(pitch)*(1.-free)
    f['cross']=roll
    f['rom']=landing
    f['k']=current
    f['swing_gate']=free
    stance=mix(d['knee'][idx],d['knee'][idx+2],landing)*RAD
    bend=f['bend']+stance*(1.-free)*.78+kp*bell*.84
    f['bend']=limit(smooth(bend,.025*a.p.hz),.112,2.28,.018)
    f['bend']-=ease(f['bend'],.18,.69)*a.unload*(.88-.30*free)*.595
    f['pole']=f['pole']+s*.058*bell*a.care
    return f

def settle_reach(a,feet,hip):
    # The rocker adjustment is a few mm. Near full extension, omitting
    # that small remaining reach drives the knee through a visible snap.
    # Lower the shared pelvis in advance and ease out over several samples.
    from feet12 import soft_envelope,smoother_min
    bounds=[]
    for j,f in zip((69,83),feet):
        relative=f['ank']-a.root-mv(hip,L[j])
        lateral=length(flat(relative))
        ab=length(L[j+1]);bc=length(L[j+2])
        reach=np.sqrt(ab*ab+bc*bc+2*ab*bc*np.cos(.134))
        cap=np.sqrt(np.maximum(.01,reach**2-lateral**2))
        bounds.append(-relative[:,1]-cap)
    diff=-smoother_min(-np.stack(bounds),.00176)
    tone=soft_envelope(diff,a.p.hz*.061,.0032)
    reserve=.00195*np.logaddexp(0.,tone/.00195)
    a.reserve=reserve+.00064*np.logaddexp(0.,(diff-reserve)/.00064)
    a.root[:,1]-=a.reserve
def prebalance(a,feet,hip):
    """Use clearance demand on the approach leg to seat the loaded hip
    before a large drop. Otherwise the front knee straightens far too early."""
    from feet12 import soft_envelope,smoother_min
    if not hasattr(a,'baseGrade'):return
    p=a.p;hz=p.hz
    bounds=[]
    for f,j in zip(feet,(69,83)):
        relative=f['ank']-mv(hip,L[j])-a.root*np.array([1.,0.,1.])
        ab=length(L[j+1]);bc=length(L[j+2])
        incoming=ease(-a.baseGrade,.025,.297)
        safe=.154+(.098+.143*incoming)*a.care
        minimum=limit(f['bend']*.712,.124,safe,.014)
        size=ab*ab+bc*bc+2*ab*bc*np.cos(minimum)
        possible=relative[:,1]+np.sqrt(np.maximum(.013,size-length(flat(relative))**2))
        bounds.append(possible)
        # Keep the angular term influential as a moving knee extends. The coupled solve still
        # accommodates small residuals at the foot and maintains at least one grounded foot.
        approaching=ease(f['phase'],-.22,-.118)*(1-ease(f['phase'],.104,.227))
        f['flexion_keep']=a.care*(.19+.58*approaching)
    diff=a.y_info['desired']-smoother_min(np.stack(bounds),.0028)
    demand=soft_envelope(diff,.081*hz,.008)
    lower=.0031*np.logaddexp(0.,demand/.0031)
    a.pre_lower=smooth(lower,.044*hz)
    a.y_info['desired']-=a.pre_lower*.91

def hill_legs(a,feet):
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    vertical(a,feet,r[1])
    prebalance(a,feet,r[1])
    joint_solve(a,feet,r[1])
    for f in feet:f['ank'][:,1]+=a.groundY
    a.root[:,1]+=a.groundY
    for f in feet:
        # The ankle solve is coupled with a compliant rocker. Re-evaluate
        # the real supporting plane after it rolls; no flat sole correction
        # may pull the heel into a descending face.
        if 'cross' not in f:continue
        dy=need_y(a.surface,f['ank'],f['yaw'],f['p'],f['toe'],f['cross'])-f['ank'][:,1]
        support=1.-ease(f['lift'],.002,.035)
        # A lifting foot may already clear the crest. Pulling it back into
        # contact to save millimetres makes a near-straight knee kick twice.
        soft=.0015*np.logaddexp(0.,dy/.0015)
        seed=ease(f['newbend'],.145,.63)*ease(f['lock'],.33,.97)
        offset=mix(soft,dy,.62*support*seed)
        f['adjust12']=offset
        f['ank'][:,1]+=smooth(offset,.029*a.p.hz)
    settle_reach(a,feet,r[1])
    solve_legs(a,feet,r)
    for j,f in zip((71,85),feet):
        r[j]=ry(f['yaw'])@xyz(f['p'],0,f['cross'])
        r[j+1]=ry(f['yaw'])@xyz(f['toe'],0,f['cross'])
    a.feet=feet
    return r
def render(a):
    feet=[lifted_foot(a,s)for s in (-1,1)]
    r=hill_legs(a,feet)
    torso(a,r);arms(a,r)
    a.world=r
    x=fixq(from_world(a.root,r)[a.window].copy())
    return x
def hike(profile,debug=False):
    if isinstance(profile,dict):profile=Hike(**profile)
    a=HikeTime(profile)
    x=render(a)
    assert np.isfinite(x).all()
    return (x,a)if debug else x

