"""Parametric stair flights. Plan alternating contacts, then solve the entire
path on a single clock including approach, last riser and platform turn.
"""
from phase12 import *
from dataclasses import replace
from kin12 import EY,EZ,smoother
from kin12 import rig as _rig
from steer12 import learned_turn
from step_model12 import steps,period,evaluate,decode,point
from surface12 import toe_patches
from feet12 import foot_plan,straight_hip,vertical,rocker,solve_legs
from hike12 import settle_reach
from couple12 import joint_solve
from body12 import arms,torso
from blocks12 import ledges

@dataclass
class Stairs(Walk):
    count:int=9
    tread:float=.31
    rise:float=.176
    elevation:tuple=()
    skip:int=1
    speed:float=1.154
    version:str='D_multi'
    before:int=4
    after:int=6
    turn:float=0.
    left_lead:bool=True
    assertive:float=.71
    period:float=0.
    response:float=1.
    emphasis:float=1.
    unload:float=1.
    def closed(self):
        super().closed()
        assert self.gait in ['walk','run'] and self.skip in [1,2] and not self.angles and not self.burst
        assert 1<=self.count<=36 and self.before>=1 and self.after>=2 and abs(self.turn)<=99.
        assert .249<=self.tread<=.463 and (not self.elevation or len(self.elevation)==self.count)
        assert .0<=self.assertive<=1. and 0.<=self.response<=1. and 0.<=self.emphasis<=1.3 and 0.<=self.unload<=1.23
        a=np.asarray(self.elevation or [self.rise])
        assert np.sign(a).min()==np.sign(a).max() and np.all((abs(a)>.065)&(abs(a)<=.232))
        if self.skip>1:assert self.tread<=.341 and np.max(abs(a))<=.194
        assert (.688<=self.speed<=1.59 if self.gait=='walk' else 1.74<=self.speed<=3.15)
        if self.period:assert .224<=self.period<=.86
        return self

class Flight:
    def __init__(self,p):
        self.spec=p
        self.steps=np.arange(p.count)*p.tread
        self.levels=np.r_[0.,np.cumsum(p.elevation or [p.rise]*p.count)]
        self.sign=np.sign(self.levels[-1])
    def __call__(self,x,z):
        return np.take(self.levels,np.searchsorted(self.steps,z,side='right'))
    def points(self,xyz):return self(xyz[...,0],xyz[...,2])
    def scene(self):
        tail=self.path[-1]
        half=np.clip(tail[0],min(0.,self.path[:,0].min()),max(0.,self.path[:,0].max()))*.5
        return ledges(self.steps,self.levels,min(-1.,self.path[:,2].min()-1.78),max(self.path[:,2].max()+1.67,self.steps[-1]+1.3),
                     width=1.69,last=(half,1.98+2*abs(half)),name='梯段与平台')

def stair_plan(p):
    p.closed()
    rng=np.random.default_rng(int(p.seed)+6729)
    world=Flight(p)
    run=float(p.gait=='run')
    n=int((p.count+p.skip-1)//p.skip)
    # Pads cover two extra seconds at all supported entry speeds.
    seq=np.arange(-p.before-19,n+p.after+20)
    first=-seq[0];end=n+first
    foot=(1.-(seq%2)*2.)*(1. if p.left_lead else -1.)
    at=lambda k:k+first
    full=p.tread*p.skip
    index=np.clip(seq*p.skip,0,p.count)
    y=world.levels[index]
    natural=float(phase_model(bool(run)).tempo(np.clip(p.speed,*phase_model(bool(run)).v[[0,-1]])))
    duration=60./natural
    pace=p.speed*duration
    # Shorten the approach and restart in advance of a change of direction.
    d=p.tread
    rot=p.turn*RAD
    turn_steps=2.35+1.71*abs(rot)+run*.95
    h=rot*smoother(seq,n-.84,n+turn_steps-.63)
    course=rot*smoother(seq,n+.02,n+turn_steps+.06)
    turnweight=ease(np.abs(np.gradient(h)),.075,.43)
    alpha=ease(seq,-2.44,.83)*(1.-ease(seq,n,n+2.76))
    widths=mix(pace*(1.-turnweight*(.215+.116*run)),full,alpha)
    treads=(index-np.roll(index,1))*d
    widths[(seq>=1)&(seq<=n)]=treads[(seq>=1)&(seq<=n)]
    widths[at(0)]=min(widths[at(0)],full+.137+.121*run)
    short=np.minimum(1.,widths/(pace+.01))
    planar=V(np.sin(course)*widths,0.,np.cos(course)*widths)
    path=np.cumsum(planar,0);path-=path[first].copy()
    # Project the ankle rest location, with room on the tread for the toes.
    path[:,2]+=-.5*d-.055
    stair_in=np.minimum(1.,np.abs(np.diff(y,prepend=y[0]))/.051)
    step_size=mix(widths,np.roll(widths,-1),.5)
    measuredHeight=np.diff(y,prepend=y[0]);count=stair_in+np.roll(stair_in,-1)
    r=(measuredHeight+np.roll(measuredHeight,-1))/np.maximum(1.,count)
    amount=ease(seq,-1.65,.774)*(1.-ease(seq,n-.67,n+1.74))
    up=np.median(p.elevation or [p.rise])*p.skip
    rs=np.where(abs(r)>.01,r,up)
    ds=np.clip(np.where(count>0,(widths*stair_in+np.roll(widths*stair_in,-1))/np.maximum(count,1.),full),.218,.71)
    lengths=period(ds,rs,run,p.assertive)
    if p.period:lengths=lengths*0.+p.period
    dur=mix(duration*(.92+.08*short),lengths,ease(seq,-2.1,.86)*(1.-ease(seq,n,n+2.16)))
    dur*=1.+turnweight*(.036+.047*run)
    dur=dur*(1+p.life*smooth(rng.normal(size=len(seq)),.86)*.034)/p.tempo
    dur=limit(dur,.203,.879,.012)
    times=np.cumsum(dur);times-=times[at(-p.before)]
    total=float(times[at(n+p.after)])
    world.path=path[at(-p.before):at(n+p.after)+1]
    at_time=(dur+np.roll(dur,-1))*.5
    cond=evaluate(ds,rs,at_time,run,np.gradient(h)*foot,p.assertive)
    table=steps()
    knobs=dict(zip(table['keys'].tolist(),cond.transpose(2,0,1)))
    # Use the central pass cluster to place ankles; a narrower tread needs room
    # for both knees even if this character has a slim pelvis.
    side=mix(.058-.0035*run,limit(knobs['width'][:,30],.048,.088,.007),amount)
    side+=.014*turnweight+.006*amount+smooth(rng.normal(size=len(seq)),.43)*.0044*p.life
    side=limit(side*p.stride_width,.051,.111,.005)
    toe=foot*limit(knobs['r_footy'][:,30]*.68,-.054,.169,.035)
    anchor=path+mv(ry(h),V(side*foot,0,0))
    anchor[:,1]=y
    return dict(k=seq,n=n,world=world,foot=foot,center=path,y=y,head=h,track=course,roll=h+toe,anchor=anchor,
                at_time=at_time,times=times,total=total,amount=amount,blend=alpha,rs=rs,ds=ds,phase=cond,
                pace=pace,wide=widths,motion=knobs,direction=stair_in,run=run)

class StairTime(Timeline):
    def __init__(self,p):
        self.schedule=stair_plan(p)
        self.surface=self.schedule['world']
        super().__init__(replace(p,seconds=self.schedule['total']))
    def angular(self,t):
        p=self.p;g=self.schedule;hz=p.hz
        # The phase clock runs without restarting at either end.
        self.passClock=a=PchipInterpolator(g['times'],g['k'])(t)
        self.passRate=rate=smooth(np.gradient(a,t),.048*hz)
        self.surround=smooth(np.interp(a,g['k'],g['amount']),.075*hz)
        self.stair=self.surround*p.response
        self.yhop=smooth(np.interp(a,g['k'],g['y']),.085*hz)
        self.path=CubicSpline(g['k'],g['center'],axis=0)(a)
        self.heading=h=CubicSpline(g['k'],g['head'])(a)
        self.heading_speed=np.gradient(h,t)
        self.heading_slow=smooth(h,hz*.052)
        self.v=length(flat(np.gradient(smooth(self.path,hz*.094),t,axis=0)))
        self.s=integrate(self.v,t);self.s-=self.s[self.pad]
        self.pace_v=limit(self.v,.632+1.44*g['run'],2.1+1.53*g['run'],.061)
    def phase_profile(self):
        p=self.p;g=self.schedule
        self.runs=self.one*g['run']
        self.phi=(self.passClock+.526-.056*self.runs+(0. if p.left_lead else 1.))*.5
        self.cad=self.c0=60.*self.passRate
        self.decode()
        self.ratio=limit(self.ratio,.35,1.27,.022)
        learned_turn(self)
        ph=self.passClock;hz=p.hz
        step=decode(g['phase'],g['foot'],ph,g['k'][0])
        self.stairResponse=v={k:smooth(x,.0235*hz)for k,x in step.items()}
        from stair_life12 import amplify
        amplify(self)
        apply(self)

def apply(a):
    g=a.schedule;v=a.stairResponse;w=a.stair
    p=a.p;hz=p.hz;run=g['run']
    y=a.y
    def at(t):return a.shift(w,t)
    side=v['sway']
    a.sway=mix(a.sway,side,.65*w)
    z0=.029+.118*run
    advance=limit(v['shiftZ'],-.066,.137,.008)
    # The support location is defined at the load pass, not at heel strike.
    base=mix(z0,advance,a.surround)+a.depth*(1.-.83*a.surround)
    a.depth=base
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))
    height=v['height']
    a.vertical=mix(a.vertical,height-smooth(height,.267*hz),w*.89)
    a.groundY=a.yhop
    a.preload=limit(height,.735,.907,.017)
    # A turn on the landing may start before the trailing foot has arrived.
    reach=at(.124);onLoad=at(.025)
    for name,weight in [('hip_yaw',.76),('hip_roll',.94),('chest_yaw',.767),('chest_roll',.912),('side_bend',.765)]:
        amp=1.05 if name in ['hip_roll','chest_roll','chest_yaw']else 1.
        y[name]=mix(y[name],v[name]*amp,weight*onLoad)
    pitch0=y['pitch']*.73+.031
    forward=limit(v['pitch'],-.047,.482,.027)
    a.extra_lean=a.extra_lean+(forward-pitch0)*.908*reach
    a.add_hip_pitch=a.add_hip_pitch+(limit(v['hip_pitch'],-.233,.341)-(-.042+run*.146))*.814*reach
    a.eyes=a.eyes+(limit(v['head_pitch']*.86,-.021,.421)-.025)*at(.289)
    a.gaze_lead=a.gaze_lead+limit(v['head_yaw'],-.133,.133)*.44*reach
    for s in ['l_','r_']:
        for key,lo,hi,scale in [('up_arm',-1.22,.73,.605),('fore',-.63,1.94,.644),('out_arm',.048,.43,.53),('out_fore',-.44,.374,.568)]:
            target=limit(v[s+key],lo,hi,.026)
            prior=y[s+key]
            # The source includes carrying packs and holding objects. Retain
            # independent unoccupied hands and some of the base arm swing.
            y[s+key]=mix(prior,target,reach*(scale+.045*run))
    # A fast approach can carry the M4 trunk and shoulder effort over
    # the stairs. Do not force the sprint leg swing through stair treads.
    if run and p.effort>0.:
        from rush12 import template
        v=template(np.clip(a.pace_v,2.88,5.3),1.04+time_noise(a.t,a.seed,.87,.072)*p.life,a.phi)
        effort=np.clip(p.effort,.0,1.)*(.682+.294*a.surround)
        forward0=pitch0+a.extra_lean
        tilt=limit(v['pitch'],.31,.553,.028)
        hp=limit(v['hip_pitch'],.126,.442,.04)
        a.extra_lean=a.extra_lean+(tilt-forward0)*.798*effort
        a.add_hip_pitch=a.add_hip_pitch+(hp-.104-a.add_hip_pitch)*.70*effort
        a.eyes=a.eyes+limit(-.008+v['head_pitch']*.16,-.04,.07)*effort
        for k in ['hip_roll','chest_roll','chest_yaw','side_bend']:
            y[k]=mix(y[k],v[k],.33*effort)
        for s in ['l_','r_']:
            for k in ['up_arm','fore','out_arm','out_fore']:
                q=s+k
                y[q]=mix(y[q],v[q],(.51-.299*a.surround)*effort)
    a.root[:,1]=0.
    descending(a)



def indices(a,side):
    # A whole swing of this leg is centered on the opposite foot's pass.
    g=a.schedule;clock=a.passClock
    off=1. if side*g['foot'][-g['k'][0]]>0 else 0.
    prev=np.floor((clock-(1.-off))*.5)*2.+(1.-off)
    k=(prev+1.-g['k'][0]).astype(int)
    return k,clock-prev-1.
def step_clearance(world,ank,yaw,p,toe,roll=0.,buffer=0.):
    local=mv(ry(yaw)[:,None],toe_patches(p,toe,roll))
    z=ank[:,None,2]+local[:,:,2]+buffer*world.sign
    y=world(0.,z)
    return np.max(y-local[:,:,1],axis=1)
def envelope(danger,dt,time):
    # A smooth upper envelope protects an upcoming riser without instant
    # vertical teleports at a discontinuous ground plane.
    width=time/dt
    from scipy.ndimage import maximum_filter1d
    out=np.maximum(.0,danger)
    a=maximum_filter1d(out,max(1,2*int(.58*width)+1),mode='nearest')
    z=smooth(a,.41*width)
    for scale in [.24,.119]:
        diff=out-z
        offset=.0013*np.logaddexp(0.,diff/.0013)
        z+=smooth(offset,scale*width)
    return z
def stair_foot(a,s):
    p=a.p;t=a.t;hz=p.hz
    g=a.schedule;run=g['run'];ids=g['k']
    f=foot_plan(a,s)
    k,fraction=indices(a,s);ix=k-1;jx=k+1
    start=g['anchor'][ix];end=g['anchor'][jx]
    rise=end[:,1]-start[:,1]
    responses=point(g['phase'],k,fraction)
    cmd=dict(zip(steps()['keys'].tolist(),responses.T))
    # A constant task value for the entire passage, independent of either endpoint.
    # The landing points themselves are shared by both adjacent steps.
    amount=np.maximum(g['direction'][k],g['direction'][jx])
    go=smoother(fraction,-.54-.192*run,.502+.18*run)
    raw=cmd['over']
    progress=limit(raw,-.008,1.014,.008)
    progress=progress*ease(fraction,-.58-.16*run,-.178-.09*run)
    progress=mix(progress,1.,ease(fraction,.252+.14*run,.49+.21*run))
    pos=mix(go,progress,.882)
    # Tail and toe are both kept at their support heading while weighted.
    strike=ease(fraction,-.522-.205*run,-.193-.074*run)*(1.-ease(fraction,.228+.102*run,.479+.224*run))
    ab=cmd['freePitch'];bt=cmd['Lfree']
    soft=ease(fraction,-1.,-.686)*(1.-ease(fraction,.639,.974))
    ang=limit(ab,-.23,1.126,.017)*soft
    toe=limit(bt,-.129,.968,.023)*soft
    # Toe cannot pass the proximal joint when the ankle rolls on the stair.
    toe=ang+limit(toe-ang,-.611,.164,.027)
    yawr=mix(g['roll'][ix],g['roll'][jx],go)
    roll,depth=rocker(ang,toe)
    desired=mix(start,end,pos[:,None])
    desired[:,1]=0.
    shift=(.008+.014*run)*strike
    desired+=mv(ry(yawr),V(s*shift,0.,depth))
    # The incoming and departing ordinary strides retain their measured
    # curvature. Reanchor both ends to the new pressure points first.
    template=f['anchor']
    prim=sample(a.passClock,template,ids)
    adjust=g['anchor']-prim
    adjust[:,1]=0.
    loc=mix(adjust[ix],adjust[jx],go[:,None])
    flatfit=f['ank']+loc
    flatfit[:,1]=0.
    flatyawAnchor=sample(a.passClock,f['yaw'],ids)
    flatang=f['yaw']+mix((g['roll']-flatyawAnchor)[ix],(g['roll']-flatyawAnchor)[jx],go)
    # Adjacent swings share one physical loaded ankle. Blend near mid-stance.
    event=np.maximum(g['direction'],np.roll(g['direction'],-1))
    anchor0=np.maximum(event,np.roll(event,1))
    edge=ease(np.abs(fraction),.757,.989)
    contact_amt=np.where(fraction<0.,anchor0[ix],anchor0[jx])
    a0=mix(amount,contact_amt,edge)
    mixank=mix(flatfit,desired,a0[:,None])
    yaw=mix(flatang,yawr,a0)
    ankle=mix(f['p'],ang,a0)
    phalanx=mix(f['toe'],toe,a0)
    h,z=rocker(ankle,phalanx)
    # Before the first rise, ordinary running reaches past the final
    # footprint and recoils. After the last drop, toe-off sweeps the heel
    # backwards. Both arcs would otherwise try to climb a second riser.
    # Bend the approach tangentially instead of heaving the whole foot up.
    near0=(g['k'][k]==-1)&(a.surface.sign>0.)
    near1=(g['k'][k]==g['n']+1)&(a.surface.sign<0.)
    ap=mixank[:,2]-end[:,2]-z
    ex=start[:,2]+z-mixank[:,2]
    mark=.009+.004*run
    delta=(.007*np.logaddexp(0.,(ap-mark)/.007))*near0
    delta-=(.007*np.logaddexp(0.,(ex-mark)/.007))*near1
    mixank[:,2]-=smooth(delta,.019*hz)
    # One lift, one landing, including the first and last riser where the
    # support-to-support height difference is half the value of an interior swing.
    size=np.minimum(1.,abs(rise)/np.maximum(.063,2.*abs(g['rs'][k])))
    loft=limit(cmd['loft'],-.002,.441,.003)
    loft=loft*strike*(.364+.636*size)
    ground=mix(start[:,1],end[:,1],pos)
    lift=mix(f['lift'],loft,a0)
    aim=h+ground+lift
    expected=step_clearance(a.surface,mixank,yaw,ankle,phalanx,buffer=.009)
    risk=expected+.00118-aim
    add=envelope(risk,a.dt,.096-.024*run)
    starty=aim+add
    ank=mixank.copy()
    ank[:,1]=starty-a.groundY
    f['first_pred']=ank.copy()
    f['ank']=smooth(ank,.013*hz)
    f['p']=smooth(ankle,.014*hz)
    f['toe']=smooth(phalanx,.014*hz)
    f['yaw']=smooth(yaw,.022*hz)
    f['lock']=mix(f['lock'],1.-strike,a0)
    f['floor']=h
    f['k']=ids[ix]
    f['rom']=mix(go,pos,amount)
    f['lift']=lift+add
    f['y_under']=ground-a.groundY
    f['hit']=add
    f['target']=amount
    f['roughness']=a.surround
    f['relative_pitch']=f['p']
    f['gradient']=a.q0
    f['explicit']=strike*amount
    f['swing']=strike
    v=a.stairResponse;pref='r_'if s>0 else'l_'
    intend=limit(v[pref+'knee'],.171,2.358,.014)
    f['bend']=mix(f['bend'],intend,.923*a.stair)
    f['pole']=mix(f['pole'],s*limit(v[pref+'pole'],-.106,.317,.02),.601*a.stair)
    return f
def descending(a):
    # Following the centre of mass and preserving the support knee can pull
    # in opposite directions. First record the measured cadence component,
    # align it to preparation for the next contact, and then fit the two
    # support knees together. Avoid later displacing a solved support.
    g=a.schedule;p=a.p
    if not hasattr(a,'life_constraints') or not p.unload or a.surface.sign>0:return
    from stair_life12 import load_life
    z=load_life()
    strength=p.unload*a.stair
    short=ease(g['n'],2.,5.)
    amplitude=strength*short
    if not np.any(amplitude):return
    run=g['run'];hz=p.hz
    tau=float(np.median(g['at_time'][g['direction']>0.]))
    v=a.stairResponse
    def wave(x):
        residual=x-smooth(x,tau*.62*hz)
        return smooth(residual,tau*.088*hz)
    y=wave(v['height'])
    rms=np.sqrt(smooth(y*y,tau*hz*.91)+.000022)
    cap=limit(a.life_constraints[:,z['labels'].tolist().index('height')],.039,.083,.004)
    target=cap*.243*(.92-.046*run)
    req=np.tanh(y/(1.53*rms))*target*1.703
    phased=a.shift(req,.174*tau)
    base=a.preload-smooth(a.preload,hz*tau*.57)
    factor=(.80-.16*run)*amplitude
    guide=limit(factor*(phased-base-.0035)*1.88,-.038,.036,.004)*amplitude**.34
    a.preload=a.preload+guide
    a.vertical=a.vertical+guide*.63
    # Increase alternating arm contrast only when the arms have enough room;
    # introduce a small slow offset shared by trunk orientation and gaze.
    y=a.y
    noise=time_noise(a.t,a.seed,tau*1.96,.57)*p.life
    fix=amplitude*(.2+.8*(1.-run))
    for field in ['up_arm','fore']:
        u='l_'+field;r='r_'+field
        mean=.5*(y[u]+y[r])
        swing=.5*(y[u]-y[r])
        adjust=fix*(.197+.078*noise)*swing
        y[u]=y[u]+adjust
        y[r]=y[r]-adjust
    a.extra_side=a.extra_side+amplitude*(wave(v['side_bend'])*.612+v['sway']*.49+.009*noise)
    a.extra_lean=a.extra_lean+amplitude*noise*.026
    a.eyes=a.eyes+a.shift(amplitude*(.04*noise+.49*wave(v['head_pitch'])),.137)
    a.gaze_lead=a.gaze_lead+amplitude*time_noise(a.t,a.seed,1.18,.035)*p.life
    a.pose_lead=a.pose_lead+fix*v['chest_yaw']*.17
def guard_shin(a,r,j,s,high,low,side,spread,ray):
    # When the thigh is lifted, the palm passes a larger section of the
    # leg than on flat ground. Estimate clearance in the moving pelvic frame.
    # The late elbow arc is carried by the shoulder, not by wrist deviation.
    fem=69 if s<0 else 83
    q=tr(a.R)
    upper=mv(r[1],L[2])+mv(r[2],L[3])+mv(r[3],L[j-1])+mv(r[j-1],L[j])
    hip=mv(r[1],L[fem])
    thigh=mv(q@r[fem],L[fem+1])
    arm=ray(high,side*s);fore=ray(low,spread*s)
    p0=mv(q,upper-hip)+mv(ry(a.arms_turn),arm*length(L[j+1])+fore*length(L[j+2]))
    dist=[]
    for k in [.0,.058,.104]:
        point=p0+k*mv(ry(a.arms_turn),fore)
        tc=np.clip(dot(point[:,1:],thigh[:,1:])/np.maximum(.024,dot(thigh[:,1:],thigh[:,1:])),.0,.80)
        err=point-thigh*tc[:,None]
        ell=np.sqrt(err[:,1]**2+(err[:,2]*.886)**2)
        plane=.117-.024*tc
        wish=plane*np.sqrt(np.maximum(.002,1.-(ell/.163)**2))
        dist.append(wish-err[:,0]*s)
    need=np.maximum.reduce(dist)
    hold=.006*np.logaddexp(0.,need/.006)
    impulse=smooth(np.minimum(hold,.055),a.p.hz*.057)
    amount=.67*impulse+.40*smooth(hold,a.p.hz*.106)
    side=side+a.shift(amount,.027)*.46/length(L[j+1])
    spread=spread+a.shift(amount,-.009)*.57/length(L[j+2])
    return side,spread


# Match the ball marker in movement.rig.sole on the portable skeleton.
_LEFT_TOES = ids[_rig['names'].index('leftToes')]
_RIGHT_TOES = ids[_rig['names'].index('rightToes')]
_BALL_HEIGHT_M = 0.002
_BALL_FORWARD_FROM_TOES_M = 0.012

# Running ascent targets. Positive pitch raises the heel.
_STANCE_WIDTH_M = 0.21
_TOE_OUT_DEG = 6
_PLANTED_PITCH_DEG = 1
_LANDING_PITCH_DELTA_DEG = -4
_PUSH_PITCH_DELTA_DEG = 51
_LANDING_TOE_DEG = -14
_PUSH_TOE_DEG = 48

_PELVIS_FORWARD_BIAS_M = 0.02
_PELVIS_LOWERING_M = 0.022
_PELVIS_DIP_AMPLITUDE_M = 0.010
_PELVIS_SWAY_AMPLITUDE_M = 0.016


def ball_offset(foot):
    """World displacement from the ankle to the ball marker used by motion checks."""
    toe_id = _LEFT_TOES if foot['s'] < 0 else _RIGHT_TOES
    joint = mv(xyz(foot['p']), L[toe_id])
    pad = mv(xyz(foot['toe']), [0, _BALL_HEIGHT_M - T[toe_id, 1], _BALL_FORWARD_FROM_TOES_M])
    return mv(ry(foot['yaw']), joint + pad)


def _contact_weight(phase, *, engage, release):
    """Blend in over the first interval, hold at one, then blend out over the second."""
    return smoother(phase, *engage) * (1 - smoother(phase, *release))


def plant_forefoot(run, foot, top, depth, setback):
    """Phase zero is this foot's scheduled pass. One unit spans consecutive
    passes of opposite feet, even when the time between them varies.
    """
    plan = run.schedule
    side = foot['s']
    mid, swing = indices(run, side)
    # The nearest pass of this foot lies one pass either side of mid-swing.
    index = mid + np.where(swing < 0, -1, 1)
    step = plan['k'][index]
    phase = run.passClock - step
    uphill = (step > 0) & (step < top)

    # Widen the swing first. Lock forward travel before the ball touches
    # the tread and retain that lock as the foot starts to lift.
    reach = uphill * _contact_weight(phase, engage=(-0.90, -0.35), release=(0.19, 0.87))
    lock = uphill * _contact_weight(phase, engage=(-0.72, -0.41), release=(0.22, 0.58))
    load = uphill * _contact_weight(phase, engage=(-0.61, -0.32), release=(0.10, 0.38))
    height = plan['y'][index]
    edge = (np.rint(height / run.p.rise) - 1) * run.p.tread
    pivot = V(side * _STANCE_WIDTH_M / 2, height - run.groundY, edge + depth)
    ball = foot['ank'] + ball_offset(foot)
    ball[:, 2] -= setback * reach
    ball = mix(ball, pivot, V(reach, load, lock))

    # Flatten the toes on landing, then let the heel lead the toe roll.
    landing = 1 - smoother(phase, -0.32, -0.08)
    heel_lift = ease(phase, -0.11, 0.45)
    toe_roll = smoother(phase, 0.28, 0.62)
    pitch = RAD * (_PLANTED_PITCH_DEG + _LANDING_PITCH_DELTA_DEG * landing
                   + _PUSH_PITCH_DELTA_DEG * heel_lift)
    toe = RAD * (_LANDING_TOE_DEG * landing + _PUSH_TOE_DEG * toe_roll)
    foot['yaw'] = mix(foot['yaw'], side * _TOE_OUT_DEG * RAD, reach)
    foot['p'] = mix(foot['p'], pitch, reach)
    foot['toe'] = mix(foot['toe'], toe, reach)
    foot['ank'] = ball - ball_offset(foot)


def uphill_contacts(run, feet):
    """Carry the torso over the running contacts before solving leg reach."""
    request = getattr(run, 'request', None)
    depth = getattr(request, 'forefoot_depth', None)
    if depth is None or run.p.skip != 2 or run.p.rise <= 0:
        return

    # The uppermost support belongs to the turn, including on odd flights.
    top = (request.highest + 1) // 2
    clock = run.passClock
    # Blend from the approach into the climb. End the dip one pass before
    # the turn, while the horizontal shift eases out over the landing.
    climb = _contact_weight(clock, engage=(-0.6, 1.3), release=(top - 1.75, top + 0.25))
    load = climb * (1 - smoother(clock, top - 2, top - 1))
    first_side = run.schedule['foot'][-run.schedule['k'][0]]

    # The neutral ball is 116 mm ahead of the ankle, which stair_plan places
    # 55 mm behind the tread centre. Use the rounded offset for the setback.
    neutral_ball_lead_m = 0.06
    setback = run.p.tread / 2 + neutral_ball_lead_m - depth
    run.root[:, 2] -= climb * (setback - _PELVIS_FORWARD_BIAS_M)

    # Dip on every pass and alternate the lateral shift with the support foot.
    dip = _PELVIS_DIP_AMPLITUDE_M * np.cos(2 * PI * clock)
    run.root[:, 1] -= load * (_PELVIS_LOWERING_M + dip)
    run.root[:, 0] += _PELVIS_SWAY_AMPLITUDE_M * climb * first_side * np.cos(PI * clock)
    for foot in feet:
        plant_forefoot(run, foot, top, depth, setback)


def stair_legs(a,feet):
    n=len(a.t);t=a.t
    r={0:np.broadcast_to(ID,(n,3,3)),1:straight_hip(a)}
    from steer12 import separate
    separate(a,feet)
    vertical(a,feet,r[1])
    a.y_info['desired']=mix(a.y_info['desired'],a.preload,.763*a.stair)
    # Bound deviations at the very first and last step using the actual
    # achievable height, spread over neighbours rather than a snap.
    dist=a.y_info['desired']-a.y_info['top']
    a.y_info['desired']-=.83*envelope(dist+.008,a.dt,.122)
    joint_solve(a,feet,r[1])
    uphill_contacts(a, feet)
    a.root[:,1]+=a.groundY
    for f in feet:
        f['ank'][:,1]+=a.groundY
        g=step_clearance(a.surface,f['ank'],f['yaw'],f['p'],f['toe'])
        margin=g-f['ank'][:,1]
        adjust=envelope(margin+.00057,a.dt,.061)
        f['ank'][:,1]+=adjust
        f['adjust']=adjust
    settle_reach(a,feet,r[1])
    solve_legs(a,feet,r)
    a.feet=feet
    for j,f in zip((71,85),feet):
        r[j]=ry(f['yaw'])@xyz(f['p'],0,0)
        r[j+1]=ry(f['yaw'])@xyz(f['toe'],0,0)
    return r
def stairs(config,debug=False):
    if isinstance(config,dict):config=Stairs(**config)
    a=StairTime(config)
    feet=[stair_foot(a,s)for s in [-1,1]]
    r=stair_legs(a,feet)
    a.arm_guard=guard_shin
    torso(a,r);arms(a,r)
    a.world=r
    x=fixq(from_world(a.root,r)[a.window].copy())
    assert np.isfinite(x).all()
    return (x,a)if debug else x

