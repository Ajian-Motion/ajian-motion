"""A low obstruction on a walk or at the transition from walk to run."""
from step_space13 import *
from arrival_arm13 import arrival,arm_input,PchipInterpolator
@dataclass
class SlipOver(OverBeam):
    cartesian:float=1.
    reserve_time:float=1.
    release_early:float=1.
    release:float=.82
    heel:float=.85
    catch:float=.78
    relax:float=.91
    incoming:float=1.
    def check(self):
        super().check()
        if any(not 0.<=k<=1. for k in (self.release,self.heel,self.catch,self.relax,self.incoming)):
            raise ValueError('Expected a fraction for phase and arm controls')
        return self
def close_route(q):
    # If a broad step on the original plan would straighten both legs at
    # once, try to make it a little shorter. Never reduce the input width.
    x,a=planning(q);g=a.ground
    p=a.q
    if p.release and p.longer>.015:
        # Keep enough time to get both soles past the beam on a diagonal.
        minimum=.085+.259*max(.0,p.high+p.clearance-.121)
        room=g.fromEdge+g.toEdge
        budget=max(.0,room-minimum)
        up=ease(p.high,.124,.29)
        cap=min(.82,p.longer,budget*5.19/(1.+up*.42))
        short=replace(p,automatic=False,longer=p.longer-p.release*cap,widen=.0)
        if short.longer+.009<p.longer:
            try:
                u,b=planning(short)
                if b.ground.fromEdge+b.ground.toEdge>minimum-.018 and min(b.ground.fromEdge,b.ground.toEdge)>.026:
                    x,a=u,b
            except ValueError:pass
    return x,a
def ankle_roll(x,a):
    # Prevent a trailing leg from locking straight while the centre of
    # mass passes it. Roll the ankle about the original metatarsal. The
    # toes in contact keep their position and orientation in world space.
    q=a.q;t=a.t;h=q.hz
    first,rear=a.foot;j=rear.j;lead=first.j
    if not q.heel and not q.catch:return x
    p,r=fk(x)
    d=rear.t0-first.t1
    # A short negative overlap at jogging speeds is a natural flight.
    out=x
    if q.heel:
        angle0=angle(p[j]-p[j-1],p[j-1]-p[j-2])
        base=t-first.t1
        early=(t>=first.t1-.048)&(t<=first.t1+.066)
        theta=np.median(angle0[early])
        leg=np.median(angle(p[lead]-p[lead-1],p[lead-1]-p[lead-2])[early])
        fwd=mv(r[j],EZ)
        pitch0=np.arcsin(np.clip(-fwd[:,1],-1.,1.))
        # Slow step off and a low knee angle permit earlier heel release.
        small=1.-ease(theta,.257,.462)
        both=1.-ease(leg,.211,.482)
        if small>.003:
            c=(.69+.31*both)*small
            progress=ease(d,-.056,.059)
            weight=q.heel*c*(.61+.39*progress)
            shift=smoothed_pitch(pitch0,t,first.t1,weight,h)
            # A slightly longer toe-off keeps this heel moving upward.
            boost=(.056+.034*progress)*c*q.heel
            extra=(1.-smoother(base,.021,.206))*smoother(base,-.165,-.026)*boost
            cap=np.clip(1.19-pitch0,.0,.481)
            delta=smooth(np.clip(shift+extra,.0,cap),.03*h)
            gain=smoother(base,-.259,-.135)*(1.-smoother(t,min(rear.t0+.025,rear.at-.106),rear.at-.018))
            change=delta*gain
            # Foot hinge only. Start compensating toe curl while in the air.
            heading=yaw(fwd)
            rot=ry(heading)@xyz(change,.0,.0)@ry(-heading)
            r[j]=rot@r[j]
            ankle=p[j+1]-mv(r[j],L[j+1])
            rephase(p,r,j,ankle)
            out=key_motion(out,r,j,change>1e-8)
    if q.catch:
        # Engage the landing knee a little earlier on the final few
        # centimetres of approach. Keep the heel contact and stride fixed.
        p,r=fk(out);j=lead
        knee=angle(p[j]-p[j-1],p[j-1]-p[j-2])
        window=(t>first.t1-.083)&(t<=first.t1+.051)
        lock=1.-ease(np.median(knee[window]),.18,.301)
        if lock>.002:
            ground=first.t1
            start=max(ground-.304,first.at-.152)
            preload=smoother(t,start,ground-.096)*(1.-smoother(t,ground-.066,ground+.044))
            closer=unit(p[j-2]-p[j])
            lift=(.0123*preload*q.catch*lock)
            target=p[j]+closer*lift[:,None]
            rephase(p,r,j,target)
            out=key_motion(out,r,j,lift>1e-8)
    return out
def smoothed_pitch(pitch,t,stamp,weight,hz):
    target=np.interp(t+.041,t,pitch)
    return smooth(np.clip(target-pitch,.0,.229),.043*hz)*weight
def arm_balance(x,a,model):
    q=a.q;t=a.t;h=q.hz
    if q.shoulder==.0:return shift_trunk(x,a)
    # Torso and gaze continue to respond to clearance. Keep the drive of
    # the arms at entry and let elbow bend follow the person's own swing.
    v=arm_input(x,a)
    a.q=replace(q,shoulder=.0)
    y=shift_trunk(x,a)
    a.q=q
    src=arm_input(y,a)
    first,rear=a.foot
    body=smoother(t,first.t0-.155,first.at-.021)*(1.-smoother(t,rear.at,rear.t1+.252))
    H=ease(q.high,.05,.249)
    turn=.36+.64*H
    load=q.shoulder*body
    feel=q.relax
    guide=mix(src.arm,v.arm,.73*feel)
    p,r=fk(y)
    response=None
    if q.model and q.incoming:
        result=arrival(model,*v.args)
        response=PchipInterpolator(np.linspace(-.7,1.7,25),result)(np.clip(v.u,-.7,1.7))
        # Clock values beyond those usually seen at a normal pace carry
        # little information about the opposite arm's swing.
        trust=q.incoming*q.model*(1.-.678*ease(v.period,.37,.62))
        d=response-guide
        lim=np.array([.307,.143,.296])
        guide+=smooth(lim*np.tanh(d/lim),h*.047)*np.array([.56,.48,.547])*trust
    # If both hands recoil with the chest, keep some forward reach.
    forward=np.clip(.117-guide[:,:,0].mean(1),-.048,.165)
    inc=.42*forward+.007*turn
    guide[:,:,0]+=inc[:,None]
    guide[:,:,1]+=(.022+.067*turn)
    guide[:,:,2]+=(.047+.032*turn)
    rot=ry(src.fwd)
    for u,(s,j)in enumerate(v.order):
        delta=guide[:,u]-src.arm[:,u]
        target=src.arm[:,u]+smooth(delta,h*.059)*load[:,None]
        angle0,width,elbow=target.T
        joint1=length(L[j+1]);joint2=length(L[j+2])
        arm_length=np.sqrt(joint1**2+joint2**2+2.*joint1*joint2*np.cos(np.clip(elbow,.044,2.323)))
        direction=mv(rot,V(np.sin(width)*s,-np.cos(width)*np.cos(angle0),np.cos(width)*np.sin(angle0)))
        old=p[j+2]-p[j];u0=p[j+1]-p[j]
        pole=mv(align(old,direction),u0)
        mid,wrist=bend_chain(p[j],p[j]+direction*arm_length[:,None],pole,joint1,joint2)
        r[j]=align(u0,mid-p[j])@r[j]
        r[j+1]=align(old-u0,wrist-mid)@r[j+1]
    V1=fixq(from_world(y[:,:3],r))
    out=y.copy()
    for j in (7,8,33,34):
        k=3+4*index[j]
        out[body>.00001,k:k+4]=V1[body>.00001,k:k+4]
    out=reserve(out,t,body,.095)
    return fixq(out)
def over_step(cfg,debug=False,model=None,arms=None):
    q=SlipOver(**cfg)if isinstance(cfg,dict)else cfg
    x,a=close_route(q.check())
    x=reshape(x,a,model)
    x=ankle_roll(x,a)
    x=centered(x,a)
    x=arm_balance(x,a,arms)
    y=finish_step(x,a)
    a.command=q
    return (y,a)if debug else y
