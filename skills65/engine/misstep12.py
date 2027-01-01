"""S5 | a perturbation during steady motion. Ground contact is taken
from the regular motion controller, not transferred from captured frames.
Velocities remain positive so the character can continue walking or running.
"""
from trip_field12 import *
from contact_gait12 import stride_at
from reach12 import *
from kin12 import ground,sole_area
@dataclass
class Misstep:
    speed:float=1.58
    force:float=.84
    drift:float=.103
    after_speed:float=.0
    turn:float=.0
    right:bool=False
    before:float=1.184
    after:float=1.37
    tempo:float=1.
    arm:float=1.
    life:float=.91
    seed:int=44
    hz:int=60
    def closed(self):
        if not 1.012<=self.speed<=4.391:raise ValueError('speed in m/s')
        assert not self.after_speed or .667<=self.after_speed/self.speed<=1.27
        assert not self.after_speed or .871<=self.after_speed<=4.631
        assert .08<=self.force<=1.08 and abs(self.turn)<=67. and abs(self.drift)<=.382
        assert .735<=self.tempo<=1.194 and .721<=self.arm<=1.35 and 0.<=self.life<=1.16
        assert .601<=self.before<=19. and .582<=self.after<=18. and 30<=self.hz<=120
        return self
def setup_trip(p):
    p=p.closed();hz=p.hz;rng=np.random.default_rng(p.seed+13273)
    v=p.speed;f=p.force
    terms=misstep_query(v,f,np.zeros(1))[1]
    speed=ease(v,1.48,3.15)
    # Fit turn/speed dependence at inference, rather than carrying over
    # a bend or arm trajectory from one named example.
    catch=np.clip(terms['when'],.493,.862)/p.tempo
    end=(catch+np.clip(terms['length']-terms['when'],.91,1.471)/p.tempo)
    t=np.arange(-round(hz*p.before),round(hz*(end+p.after))+1)/hz
    u=np.interp(t,[.0,catch,end],[.0,.318,1.])
    style=np.tanh(rng.normal(size=4))*.368*p.life
    raw,_=misstep_query(v,f,u,style)
    # Minor loss of forward momentum and a few quicker steps. The anchor
    # is an actual left-foot support near the beginning of the lurch.
    rate=p.after_speed or v
    drift=p.drift*(-1. if p.right else 1.)
    body=1. if not p.right else -1.
    fraction=.48*(1.+f)
    turn=float(np.clip(np.arctan2(drift,v*.725)/RAD,-21.,21.))
    deflection=((-.067,.0),(.82*catch,turn),(1.34*catch,.91*turn),(.862*end,.0),(end+.531,p.turn*body))
    loss=(.082+.092*f+.054*abs(drift))*(.94-.242*speed)
    rates=((-.229,v),(.189,v*(1.-loss)),(catch+.039,v*(1.+.137*f)),(end-.371,v*(1.+.086*f)),(end+.204,rate))
    # The first catch shortens the stride. Release into the next, longer
    # stride without changing time for the upper body or the route.
    beat=np.interp(v,[1.,1.41,2.25,3.23,4.4],[.573,.523,.397,.348,.316])
    a0=(.058+.162*f)*(.767+.38*speed)
    pulse=((-beat*.213,1.),(beat*.251,1.+.287*a0),(beat*.677,1.+1.12*a0),
           (beat*1.126,1.+.743*a0),(beat*1.717,1.-.355*a0),(beat*2.771,1.+.168*a0),(beat*3.412,1.))
    q=stride_at(t,.59+.035*speed,v,hz,p.seed,angular=deflection,rates=rates,arm=p.arm,life=p.life,style='mix',cadence=pulse)
    return SimpleNamespace(p=p,hz=hz,t=t,u=u,peak=catch,end=end,q=q,field=raw,drift=drift,drive=speed,terms=terms,rng=rng)
def torso_trip(a):
    u=a.u;t=a.t;hz=a.hz;p=a.p;q=a.q;f=p.force;m=a.field
    # Take one filtered transient, preserving the roll of each stride.
    enter=smoother(t,-.067,.217)
    exit=1.-smoother(u,.591,.976)
    load=f*enter*exit
    tilt=limit(m[:,0]-a.terms['base_pitch'],-.102,.688)
    launch=np.exp(-((u-.286)/.181)**2)
    real=p.drift*(-1 if p.right else 1)
    along=tilt*(.563+.485*f)*enter*exit+.067*load*launch
    side=load*(.646*m[:,1]+.974*real*launch+.028*np.sin(u*16.))
    torsion=load*(.537*m[:,4]-.201*real)
    end=m[:,8]
    h=q.h
    a.r={k:q.r[k].copy()for k in q.r}
    def delay(v,d):return np.interp(t-d,t,v)
    root=q.root.copy()
    root[:,1]-=load*(.037+.034*launch)+limit(-end,.0,.045,.009)*load*.738
    root[:,0]+=.047*side*np.cos(h)
    root[:,2]-=.047*side*np.sin(h)
    a.root=root
    rollD=.594*m[:,5]*load
    for j,tilt_gain,shift,bank,spin in (
        (1,.502,-.032,-side*.633,.214*torsion),
        (2,1.223,.0,-side*1.062,torsion*.426),
        (3,1.006,.034,rollD-side,torsion),(4,.516,.053,rollD*.22-.652*side,torsion*.66),
        (5,.345,.081,rollD*.13-.51*side,.525*m[:,6]*load),
        (6,1.056,.045,rollD-side,torsion),(32,.966,.041,rollD-side,torsion)):
        pitch=along*tilt_gain
        if j in (4,5):pitch+=load*(.124*launch+m[:,7]*.311)
        r=ry(h+delay(spin,shift))@xyz(delay(pitch,shift),.0,delay(bank,shift))@ry(-h)
        a.r[j]=soften(r@q.r[j],hz*.019)
    a.load=load;a.along=along;a.reach=launch
def legs_trip(a):
    """Leave the heel/toe rocker intact. Swing clearance responds to
    disturbance while the loaded leg absorbs the height changes."""
    q=a.q;hz=a.hz
    feet=[]
    for s in (-1,1):
        j=leg(s);f=q.feet[s]
        t=a.t;v=a.drive;u=a.u
        ank=q.p[j+2].copy()
        off=a.load*(1.-ease(f['lock'],.16,.966))*ease(f['lift'],.002,.044)
        # The first displaced recovery step is a little wider. The
        # trailing heel responds later. Neither arc overwrites a support.
        lift=np.exp(-((u-(.29 if s==1 else .388))/.176)**2)
        delta=V(s*(.021+.051*a.reach+.047*abs(a.drift)),.018*a.reach+.057*lift,-.057*lift)
        ank+=mv(ry(q.h),delta*off[:,None])
        foot=f.copy()
        foot.update(s=s,j=j,ank=ank,pole=f['pole']+.062*s*a.load)
        feet.append(foot)
    r=a.r
    # Project the softened support while keeping the dynamic field near
    # the air phase and the same ankle and toe orientation as regular gait.
    pay=legs_from_anchors(a.root,r,feet,hz,min_angle=.144,soft=.066,heading=q.h)
    w=smoother(a.t,-.264,-.043)*(1.-smoother(a.u,.882,1.))
    a.root=combine(q.root,a.root,w);a.pay=pay*w
    for j in (69,70,71,72,83,84,85,86):
        r[j]=combine_rot(q.r[j],r[j],w)
    a.feet=feet
def arms_trip(a):
    p=a.p;t=a.t;q=a.q;r=a.r;m=a.field;u=a.u
    for s,at in [(-1,10),(1,16)]:
        j=wrist(s)-2;w=j+2
        # The free arm leads at the loss of balance and the stepping arm
        # counters in the following stride. Retain live swing underneath.
        delay=.035*s
        slip=u-.031*s
        peak=np.exp(-((slip-.272)/.21)**2)
        left=np.exp(-((slip-.166)/.13)**2)
        right=np.exp(-((slip-.426)/.152)**2)
        # In a straight walking perturbation the R-L reach signal follows
        # the L-R relative ankle line during the first recovery. Peak flexion
        # occurs later on the bracing side. Preserve asymmetry across the step.
        angle=2.*np.pi*(q.phase+.038)
        opposition=-np.cos(angle)
        ahead=s*opposition
        cross=a.drift*s/.316
        # If the COM deviates, the downhill arm balances laterally,
        # the other forearm folds towards the trunk a little sooner.
        role=s*np.tanh(3.15*a.drift+.774*np.sin(p.seed*1.803)*p.life+.211)
        extend=np.exp(-((slip-.243)/.178)**2)
        catch=np.exp(-((slip-.36)/.196)**2)
        move=(.237*s*(right-left)+.353*ahead*peak+.184*cross*catch)*p.force
        raisehand=.314*extend+.176*peak*ahead-.285*role*catch
        u0=unit(m[:,at:at+3]+V(s*(.194+.155*role)*peak,.145*peak+.244*(s<0)*left-.174*role*catch,move*.77+.137*left-.12*catch-.152*role*peak))
        l0=unit(m[:,at+3:at+6]+V((.167+.149*role)*s*peak,.685*raisehand-.069*peak,.362*left+.866*move-.096*catch-.149*role*peak))
        g=unit(mv(tr(ry(q.h))@q.r[j],L[j+1]))
        f=unit(mv(tr(ry(q.h))@q.r[j+1],L[j+2]))
        # Blend into the computed gait on either side of the recovery.
        free=.389+.48*p.force
        hi=unit(combine(g,u0,np.clip(peak*.27+free,.0,.859)))
        low=unit(combine(f,l0,np.clip(.18*peak+free,.0,.831)))
        up=unit(smooth(hi,.049*a.hz));fore=unit(smooth(low,.053*a.hz))
        out={j-1:r[j-1]}
        arm_vectors(out,s,q.h,up,fore,curl=.224+0.*t)
        effort=limit(np.full_like(u,.57+.414*p.force),.2,1.,.021)
        blend=effort*smoother(t,-.014+delay,.282+delay)*(1.-smoother(u,.462,.876))
        for k,delta in [(j,.0),(j+1,.038)]:
            r[k]=soften(combine_rot(q.r[k],out[k],np.interp(t-delta,t,blend)),a.hz*.037)
        # Preserve each side's rolling hand posture even at deep flexion.
        down=unit(mv(r[j+1],L[w]))
        phase=tr(q.r[j+1])@q.r[w]
        wrist_goal=r[j+1]@phase
        swing=expv(mv(r[j+1],EY)*(.144*move*s)[:,None])
        wrist_target=wrist_cap(s,down,swing@wrist_goal,.533,.583,.309)
        r[w]=combine_rot(q.r[w],wrist_target,smoother(t,-.194,.027)*(1.-smoother(u,.812,1.0)))
        grip=limit(.291+.371*a.drive-a.load*.443,.083,.804)
        f={w:r[w]};fingers(f,w,s,grip)
        for k in range(w+1,w+16):
            y0=tr(q.r[par[k]])@q.r[k]
            y1=tr(f[par[k]])@f[k]
            r[k]=r[par[k]]@combine_rot(y0,y1,blend)
def misstep(cfg,debug=False):
    p=Misstep(**cfg)if isinstance(cfg,dict)else cfg
    a=setup_trip(p);torso_trip(a);legs_trip(a);arms_trip(a)
    x=fixq(from_world(a.root,a.r))
    if p.right:x=mirror(x)
    a.relative=a.t.copy()
    a.onset=-a.t[0];a.t=a.t+a.onset
    a.scene=None
    assert np.isfinite(x).all()
    return (x,a)if debug else x

