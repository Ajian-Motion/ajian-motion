"""Conditioned support-changing turns. Learned trunk/gaze cues and order;
the target gives orientation, not a list of ankle or arm keyframes."""
from rest12 import *
from feet12 import vertical,straight_hip
from body12 import torso,arms
from couple12 import joint_solve
from kin12 import EY,EZ

@dataclass
class Pivot:
    angle:float=90.
    heading:float=0.
    lead:str='inside'
    hz:int=60
    wait:float=.39
    settle:float=.63
    stance:float=.20
    stagger:float=.025
    tempo:float=1.
    life:float=.89
    seed:int=244
    gaze:float=1.
    response:float=.86

@lru_cache(1)
def model():
    with np.load(model_folder()/'M3/pivot.npz')as d:return dict(d)

def timings(data,i,rot):
    target=np.clip(rot,*data['angle'][[0,-1]])
    y=PchipInterpolator(data['angle'],data['profiles'][i],axis=0)(target)
    dur=PchipInterpolator(data['angle'],data['stats'][i],axis=0)(target)
    return y,dur

def steps(fit,grid,inside,total):
    # Derive the main shoe-rotation windows from foot role, not from clip names.
    first='r'if inside else'l';other='l'if inside else'r'
    xs=np.maximum.accumulate(fit[first+'az'])
    ys=np.maximum.accumulate(fit[other+'az'])
    # A second placement by the opening foot is only needed on large changes.
    wide=smoother(total,90.,146.)
    s=1.-wide*(1.-np.clip(102/total,.51,.77))
    a=np.interp(s*.49,xs,grid)
    b=np.interp(.49,ys,grid)
    c=np.interp(s+.51*(1.-s),xs,grid)
    q0=np.clip(a,-.804,-.448)
    q1=np.clip(b,q0+.685,.728)
    q2=np.clip(c,q1+.725,1.25)
    # Leave a brief double-support overlap. Plant rotation continues on the
    # ball of the foot during rapid changes in yaw.
    if total<88.:
        q1=np.clip(q1,.41,.69)
    d1=np.clip(q1-q0,.685,1.16)
    d2=np.clip(q2-q1,.689,1.03)
    win0=min(1.21,d1+.15)
    win1=min(1.32,d1+.166,d2+.214 if s<.972 else 1.28)
    win2=min(1.17,d2+.136)
    return {first:[(q0,win0,s),(q2,win2,1-s)],other:[(q1,win1,1.)]}

def wave(u,center,w):
    a=(u-center)/w+.5
    swing=smoother(a)
    up=np.sin(np.clip(a,0,1)*PI)**2
    return swing,up
def pivot(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Pivot(**cfg)
    p=cfg;deg=abs(p.angle)
    if not 28<=deg<=188 or not .7<=p.tempo<=1.55 or not .138<=p.stance<=.28:raise ValueError('turn, speed or stance outside range')
    if p.lead not in ('inside','outside'):raise ValueError('lead must be inside or outside')
    s=1 if p.angle>0 else -1
    i=int(p.lead=='inside')
    start=p.heading*RAD;range0=p.angle*RAD
    mdl=model()
    grid=mdl['grid'];yn=mdl['names'].tolist()
    prof,dur=timings(mdl,i,deg)
    param=dict(zip(yn,prof.T))
    footsteps=steps(param,grid,i,deg)
    D=dur[:2]/p.tempo
    center=1.99*D[0]+p.wait
    end=center+1.98*D[1]
    duration=end+p.settle
    a=Still(Idle(seconds=duration,hz=p.hz,seed=p.seed,life=p.life,stance=p.stance,
            heading=p.heading,stagger=p.stagger,support=s*(-.025 if i else .025)))
    a.cfg=p
    t=a.t;z=a.q0
    a.midpoint=center
    a.role=footsteps
    # Smooth the two halves' time base, including their derivatives at transfer.
    u=(t-center)/mix(D[0],D[1],smoother(t,center-.254,center+.254))
    d=PchipInterpolator(grid,prof,axis=0)(np.clip(u,*grid[[0,-1]]))
    y=dict(zip(yn,d.T))
    body=smoother(u,-1.755,-.911)*(1.-smoother(u,1.04,1.924))
    up=smoother(u,-1.896,-.876)*(1.-smoother(u,1.176,2.01))
    guide=ease(u,-1.81,1.88)
    fwd=mix(guide,y['heading'],.825*body)
    a.h=h=start+range0*smooth(fwd,.034*p.hz)
    a.R=ry(h);a.u=u
    feet=[]
    # Shift both ankles relative to the initial ankle midpoint. The pelvis
    # does not spin around itself; it follows whichever foot is carrying mass.
    fixed=ry(start)@np.array([0.,0.,-.045])
    weight=z.copy()
    # Opposite-foot-first steps travel in front of the planted toes. Turning
    # in place around the exact centre would sweep a foot through the other.
    opening='r' if i else 'l'
    dz_away=.016 if i else .131*ease(deg,30.,89.)+.026
    escape=ry(start)@np.array([-.022*s if not i else .032*s*ease(deg,146.,180.),0.,dz_away])
    next_hop=footsteps[opening][0][2]
    for side in [-1,1]:
        pre='r'if side==s else'l'
        tag='r_'if side>0 else'l_'
        pattern=footsteps[pre]
        foot_u=z.copy();free=z.copy();height=z.copy();weighting=z.copy();pitch=z.copy();yaw_amt=z.copy()
        for when,width,portion in pattern:
            if portion<.0002:continue
            swing,pulse=wave(u,when,width)
            # Turn the unloaded heel a little before the leg swings on wide turns.
            # Allow more angular travel over a single support exchange.
            turn,loose=wave(u,when-.007,width*(1.05+.128*smoother(deg*portion,99.,170.)))
            yaw_amt+=portion*turn
            foot_u+=portion*swing
            lift_factor=ease(deg*portion,.75,18.)
            free+=pulse*lift_factor
            footlift=lift_factor*(.023+.00013*min(102.,deg*portion))
            height+=footlift*wave(u,when,width*1.123)[1]
            weighting+=lift_factor*np.exp(-((u-when+.075)/(.431*width))**2)
            pitch+=lift_factor*pulse*(.128-.149*swing)
        y_step=foot_u*range0
        # Yaw changes under an unloaded heel. Avoid turning an ankle past the knee.
        yaw_amt=.953*yaw_amt+.047*y[pre+'az']*body+.047*fwd*(1.-body)
        heading=start+yaw_amt*range0
        facing=heading+side*(.142+.059*free)
        delta=np.clip((heading-h),-.994,.994)
        length0=.5*p.stance+.015*free
        part=foot_u/next_hop if pre==opening else foot_u
        anchor_shift=ease(part,0,1)
        length0+=max(0,.207-p.stance)*.5*anchor_shift*ease(deg,52.,100.)
        refpos=fixed+mv(ry(start+y_step),V(side*length0,z,side*p.stagger*.5))+escape*anchor_shift[:,None]
        if i and pre=='r':
            refpos-=mv(ry(start),V(s*.035*ease(deg,146.,180.)*(anchor_shift-ease(foot_u,next_hop,1.)) if next_hop<.985 else z,z,z))
        if not i and pre=='l':
            # Curve around the toe of the supporting leg before loading.
            refpos+=mv(ry(start),V(-s*.026*free,z,.024*free))
        # Rolling above the forefoot is common during the second turn.
        p0=smooth(pitch+.47*limit(y[pre+'pitch'],-.145,.34)*free,.022*p.hz)
        p1=p0*.61
        ground,dz=rocker(p0,p1)
        lift=np.maximum(.012*free,height+.17*free*y[pre+'h'])
        ankle=refpos+mv(ry(facing),V(z,ground+lift,dz))
        bounce=mix(a.rest_signal[tag+'knee'],np.clip(y[pre+'knee'],.159,.84),body)
        knee=mix(bounce,.273+.221*weighting,.27*body)
        foot=dict(s=side,ank=ankle,p=p0,toe=p1,yaw=facing,lock=1.-ease(free,.01,.278),free=free,
             anchor=refpos,phase=.186+free*.38,lift=lift,floor=ground,bend=knee,pole=side*(.089+.057*body)+.53*delta)
        feet.append(foot)
        weight+=-side*weighting
    a.path=smooth((feet[0]['anchor']+feet[1]['anchor'])*.5,p.hz*.131)
    idle_a=s*(-.025 if i else .025)
    # On two foot turns the outside step finishes on the opposite side.
    # An incorrect final support sign sent the pelvis back across the feet.
    wide=smoother(deg,96.,136.)
    idle_b=s*mix(.028 if i else -.012,-.027 if i else .016,wide)
    tar=mix(idle_a,idle_b,guide)
    rest=stance_signal(t,p.seed,p.stance,p.stagger,tar,p.life)
    a.rest_signal=rest
    a.sway=mix(rest['weight'],s*limit(y['x'],-.066,.066,.01)*.67+.030*weight,body)
    if not i:
        # Carry residual momentum into the planted leg rather than reversing
        # the centre of mass when both feet have already come to rest.
        finish=smoother(u,.455+wide*.343,1.85+wide*.17)
        a.sway=mix(a.sway,rest['weight'],finish*.81)
    a.depth=mix(rest['depth'],.023+.44*y['z'],body)
    a.vertical=limit(y['y'],-.048,.004,.005)*body-.0079*body
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))
    a.walkweight=body;a.armlife=a.one;a.armrest=1.-up
    a.bias=(1.-body)*(rest['height']-.903)-.009*body
    a.add_hip_pitch=mix(rest['hip_pitch']+.042,.042,body)
    a.head_idle=1-body*.87
    a.pose_lead=(y['chest']-fwd)*range0*body*.96
    a.extra_yaw=(y['hips']-fwd)*range0*body
    # The head may give a strong advance cue while both feet are still supporting.
    look=smoother(u,-2.18,-1.14)*(1.-smoother(u,.92,1.952))
    dyaw=range0*(y['look']-fwd)*look
    dvel=range0*(np.interp(t+.26,t,fwd)-fwd)
    a.gaze_lead=.97*np.tanh(p.gaze*(dyaw*.78+dvel*.42)/.97)
    # The eyes settle on the new heading ahead of the final foot.
    anticipation=smoother(deg,113.,163.)*smoother(u,.123,1.11)*(1.-smoother(u,1.04,1.91))
    a.gaze_lead=mix(a.gaze_lead,p.gaze*(range0*(1-fwd)-.20*a.pose_lead),.78*anticipation)
    a.eyes=RAD*2.12*np.sin(PI*guide)
    # Inertia lags the arm and sleeve direction behind the ribcage.
    a.arms_turn=(np.interp(t-.084,t,h)-h)*.79
    # Finite arm inertia is shared by both sides and reacts to a change in
    # direction. The residual follows yaw acceleration, not the yaw itself.
    lag=smooth(np.gradient(h,t),p.hz*.059)
    trail=(lag-np.interp(t-.225,t,lag))*.046+lag*.012
    carry=(lag-np.interp(t-.248,t,lag))*.066+lag*.018
    f=a.y
    f['hip_yaw']=(1-body)*rest['hip_yaw']
    f['hip_roll']=mix(rest['hip_roll'],s*y['hiproll'],body)
    f['chest_roll']=mix(rest['chest_roll'],s*y['roll'],body)
    f['side_bend']=mix(-rest['tilt'],s*y['lean'],body)
    f['chest_yaw']=(1-body)*rest['chest_yaw']
    f['pitch']=mix(rest['pitch'],y['pitch'],body)
    for side in [-1,1]:
        pre='r'if side==s else'l'
        tag='r_'if side>0 else'l_'
        f[tag+'up_arm']=y[pre+'upper']-.018+side*trail*.76
        f[tag+'fore']=y[pre+'fore']-.078+side*np.interp(t-.064,t,trail)
        f[tag+'out_arm']=np.clip(y[pre+'ua']*side*s,.139,.405)+.039*body
        f[tag+'out_fore']=np.clip(y[pre+'la']*side*s,-.084,.25)+.064+.026*body
    if p.response>0.:
        from response12 import wave as response_wave,apply_signal
        w0=response_wave('pivot',deg,u,i,p.seed,p.life)
        apply_signal(a,w0,s,body,up,p.response)
        # Inertial response must be applied after the pose projection. Putting
        # it in the prior before conditioning suppressed the arm on fast turns.
        for side in [-1,1]:
            tag='r_' if side>0 else'l_'
            speed=carry*p.response*up
            f[tag+'up_arm']+=side*speed*.86
            f[tag+'fore']+=side*np.interp(t-.061,t,speed)
            f[tag+'out_arm']+=.042*p.response*up
            f[tag+'out_fore']+=.041*p.response*up
        combo=(np.interp(t+.056,t,h)-h)*.78
        a.pose_lead+=combo*.52*p.response
        a.extra_yaw-=combo*.26*p.response
    r={0:np.broadcast_to(ID,(len(t),3,3)),1:straight_hip(a)}
    vertical(a,feet,r[1]);joint_solve(a,feet,r[1])
    solve_legs(a,feet,r);torso(a,r);arms(a,r)
    a.feet=feet;a.world=r
    bone=from_world(a.root,r)
    return (bone,a)if debug else bone
