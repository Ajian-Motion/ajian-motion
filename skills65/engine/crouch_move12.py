"""Continuous walk/run to low stride and back. The clock controlling
foot placements is evaluated before the recurrent gait is decoded."""
from lower12 import soft_shape
from low_hold12 import sway_low
from low_stride12 import *
from contact_gait12 import stride_at
from reach12 import *
from kin12 import ground,sole_area,lin
@dataclass
class CrouchMove:
    sequence:str='both'
    speed:float=1.364
    low_speed:float=1.177
    exit_speed:float=1.637
    level:float=.583
    turn:float=.0
    gaze:float=.0
    pitch:float=.0
    low_life:float=.0
    cadence:float=1.
    tempo:float=1.
    first_right:bool=True
    arm:float=1.
    before:float=1.403
    after:float=1.782
    low_time:float=2.162
    life:float=.845
    seed:int=924
    hz:int=60
    def closed(self):
        assert self.sequence in ('up','down','both','stay')
        assert .871<=self.speed<=4.482 and .731<=self.low_speed<=1.902 and .871<=self.exit_speed<=4.48
        assert .492<=self.level<=.716 and abs(self.turn)<=78. and abs(self.gaze)<=63. and -11.<=self.pitch<=22.
        assert .85<=self.cadence<=1.141 and .724<=self.tempo<=1.375
        assert 0.<=self.low_life<=1.36
        assert .71<=self.arm<=1.24 and .0<=self.life<=1.248 and 30<=self.hz<=120
        assert .79<=self.before<=18. and .81<=self.after<=18. and .589<=self.low_time<=52.
        return self
def setup_low_move(p):
    p=p.closed();hz=p.hz
    rng=np.random.default_rng(p.seed+763)
    # Use speed and level as task inputs. Leave enough time to decelerate
    # during the descent and resume the intended pace while rising.
    moving=p.low_speed
    down=p.sequence in ('down','both')
    up=p.sequence in ('up','both')
    v0=p.speed if down else moving
    v1=p.exit_speed if up else moving
    begin=(.773+.196*max(0.,v0-moving)+.19*ease(.68-p.level,.0,.17))/p.tempo
    end=(.796+.184*max(0.,v1-moving)+.174*ease(.68-p.level,.0,.17))/p.tempo
    a0=p.before if down else -begin-.17
    a1=a0+begin
    b0=(a1 if down else .0)+p.low_time
    b1=b0+end
    if not up:b0,b1=b0+p.after+1.,b1+p.after+1.
    span=(b1+p.after if up else (a1 if down else 0.)+p.low_time)
    t=np.arange(round(hz*span)+1)/hz
    u=lin(t,a0,a1);v=lin(t,b0,b1)
    # The pose reaches its maximum around the first stable low support.
    z=t*.0
    latent=np.tanh(rng.normal(size=5))*.197*p.life
    incoming=lower_query('moving',0,p.level,begin/2.064,u,.0,moving,latent)
    outgoing=lower_query('moving',1,p.level,end/2.064,v,.0,moving,latent)
    go=soft_shape(incoming['progress'],u,False,hz)if down else z+1.
    finish=soft_shape(outgoing['progress'],v,True,hz)if up else z
    profile=go*(1.-finish)
    centre=.5*(a0+a1)if down else (.5*(b0+b1)if up else t[-1]/2.)
    origin=t[np.argmin(abs(t-centre))]
    # Feed rates and orientation in physical seconds, not percent of a movie.
    keys=[(a0-.182,v0),(a1-.127,moving),(b0+.118,moving),(b1+.151,v1)]
    first=max(.0,a1-.961);last=min(t[-1],b0+.686)
    bend=first+.54*(last-first)
    path=[(first,.0),(bend,.573*p.turn),(last,p.turn)]
    relative=lambda items:tuple((float(x-origin),float(v))for x,v in items)
    period=float(stride_period(moving,p.level))/p.cadence
    model=phase_model(False)
    natural=float(model.tempo(np.clip(moving,*model.v[[0,-1]])))
    cadence=float(np.clip((120./period)/natural,.836,1.237))
    # Adapt the stance times through the transition, not just during the hold.
    walk=[(a0-.103,1.),(a1+.019,cadence),(b0-.169,cadence),(b1+.083,1.)]
    if not down:walk=walk[1:]
    if not up:walk=walk[:-1]
    local=relative(walk)
    phase=.058 if p.first_right else .558
    q=stride_at(t-origin,phase,v0,hz,p.seed,angular=relative(path),rates=relative(keys),arm=p.arm,life=p.life,style='mix',cadence=local)
    offset=q.path[0].copy()
    q.path-=offset;q.root-=offset
    for k in q.p:q.p[k]-=offset
    h=q.h
    par=low_stride(q.phase+.034,moving,p.level,np.tanh(rng.normal(size=5))*.213*p.life)
    # Cyclic terms contain the measured excursions. The mean hip height
    # and gaze come from the caller, independently of the nominal actor.
    r={k:v.copy()for k,v in q.r.items()}
    events=[]
    if down:events+=[['准备低身',a0],['低姿移动',a1]]
    if up:events+=[['边走边起',b0],['继续移动',b1]]
    if not events:events=[['低姿移动',0.],['方向调整',bend]]
    return SimpleNamespace(p=p,t=t,q=q,hz=hz,h=h,z=z,phase=q.phase,fall=go,lift=finish,load=profile,u=u,v=v,
        begin=begin,end=end,a0=a0,a1=a1,b0=b0,b1=b1,events=events,field=par,incoming=incoming,outgoing=outgoing,
        period=period,cadence=cadence,scene=None,r=r)
def carry_low(a):
    h=a.h;t=a.t;q=a.q;hz=a.hz;phase=a.phase;p=a.p;raw=a.field
    load=a.load;r=a.r
    a.sway=sway_low(t,p.seed,p.low_life*p.life)if p.low_life>0 else np.zeros((len(t),21))
    alpha=lambda shift:np.interp(t-shift,t,load)
    # The gaze is world-relative during head turns. The torso follows later.
    lead=alpha(-.077);move=alpha(-.057)
    swing=np.gradient(h,t);later=np.interp(t+.177,t,h)-h
    lurch=np.exp(-((a.u-.494)/.247)**2)
    spring=np.exp(-((a.v-.268)/.181)**2)
    wh=(.674-p.level)/.178
    sway=raw[:,1]
    vertical=raw[:,0]-np.mean(raw[:,0])
    scheduled=(.953+.116*wh)
    posture=limit(.516*raw[:,3]+.484*scheduled,.694,1.172)
    # The head does not have to follow a fully downward source posture.
    pitch=posture+.098*lurch+.05*spring+.021*np.cos(2*PI*phase)
    hip=.735*pitch+.059+.025*np.sin(4.*PI*phase)
    bank=limit(.669*raw[:,4]+.038*swing,-.209,.209)
    hip_tw=limit(raw[:,5]*.784,-.257,.257)
    rib_tw=limit(raw[:,6]*.684+later*.38,-.248,.248)
    tilt=.653*limit(raw[:,7],-.178,.178)
    roll=.689*limit(raw[:,8],-.206,.206)
    look=limit(.16*raw[:,9]+later*.65+p.gaze*RAD,-.926,.926)
    gaze=p.pitch*RAD+.108+.156*lurch+.069*spring+.017*np.sin(2*PI*phase)
    m=a.sway
    new=spine(h,pitch+1.02*m[:,3],hip,hip_tw,rib_tw+m[:,6],tilt,roll+m[:,5],bank+m[:,4],
              view=gaze+.968*m[:,8],gaze=look+.88*m[:,7],head_roll=-.303*bank)
    for k,pose in new.items():
        blend=alpha(-.168 if k==5 else (-.107 if k==4 else (.028 if k==1 else -.06)))
        r[k]=combine_rot(q.r[k],soften(pose,hz*.023),blend)
    thigh=ease(-np.gradient(q.rate,t),.31,2.19)
    # Keep the root on the same path. Only alter the within-stride
    # excursion and the reduction in height.
    y=p.level+.769*vertical+.007*np.cos(4.*PI*phase+.52)-.016*lurch
    offset=V(.74*sway+.034*swing,-.0,-.074+.49*raw[:,2]-.024*wh)
    target=q.path+mv(ry(h),offset)
    target[:,1]=y
    target+=mv(ry(h),a.sway[:,:3])
    a.root=combine(q.root,target,load)
    a.pitch=pitch
def feet_low(a):
    q=a.q;load=a.load;p=a.p;phase=a.phase;t=a.t;r=a.r
    h=a.h;hz=a.hz
    feet=[]
    for s in (-1,1):
        j=leg(s)
        f=q.feet[s]
        raw=low_stride(phase+(.5 if s<0 else 0.)+.034,p.low_speed,p.level)
        # Preserve the heel or forefoot pivot when changing foot pitch. Do
        # not make a placed foot follow a changing horizontal root location.
        yaw=f['yaw']
        base_h,ds=rocker(f['p'],f['toe'])
        ph=limit(raw[:,27],-.411,1.309,.028)
        to=limit(raw[:,28],-.454,1.187,.029)
        pitch=mix(f['p'],ph,.713*load)
        toe=mix(f['toe'],to,.648*load)
        ht,dz=rocker(pitch,toe)
        ankle=q.p[j+2].copy()
        lift=ankle[:,1]-base_h
        weight=1.-smoother(f['lock'],.0,.868)
        air=ease(lift,.001,.057)
        ex=limit(raw[:,29],.0,.106,.006)
        target=lift*.488+ex*.647*weight+.016*air
        rise=mix(lift,target,load)
        ankle+=V((dz-ds)*np.sin(yaw),ht-base_h+(rise-lift),(dz-ds)*np.cos(yaw))
        delta=mv(ry(-h),ankle-q.path)
        # A wide, clearly flexed swing goes outside the planted leg.
        nudge=(.031+.019*ease(.689-p.level,.0,.193))*(.703*weight+.297*air)
        ankle+=mv(ry(h),V(s*nudge*load,a.z,-.044*air*load))
        # Ordinary walking's knee pole already turns out. A bent stance
        # amplifies it. Use the lateral knee width in the low gait field.
        measured=limit(.051+.816*(raw[:,30]-.071),.008,.197,.018)
        pole=mix(f['pole'],s*measured,load*.969)
        v=f.copy();v.update(s=s,j=j,ank=ankle,p=pitch,toe=toe,yaw=yaw,pole=pole)
        feet.append(v)
    # The stride model supplies a local knee angle. Yaw and ankle
    # locations above have already been expressed in world space.
    pay=legs_from_anchors(a.root,r,feet,hz,min_angle=.159,soft=.057,heading=h)
    before=a.a0;start=a.b1
    mixin=smoother(t,before-.157,before+.18)*(1.-smoother(t,start-.141,start+.139))
    a.root=combine(q.root,a.root,mixin)
    for j in (69,70,71,72,83,84,85,86):
        r[j]=combine_rot(q.r[j],r[j],mixin)
    a.pay=pay*mixin
    a.feet=feet
def low_arms(a):
    p=a.p;t=a.t;q=a.q;r=a.r;h=a.h;hz=a.hz;f=a.field
    value=a.load
    for s,k in ((-1,12),(1,18)):
        j=wrist(s)-2
        ph=q.phase+(.5 if s<0 else 0.)
        hue=np.cos(2.*PI*(ph-.068))
        # Recover a forearm counter movement from the changing support.
        # Let the elbow clear the knee without a permanent wide abduction.
        reach=a.u-.083*s
        skew=np.exp(-((reach-.54)/.244)**2)
        U=unit(f[:,k:k+3]+V(-s*.136,.0,-.135*hue))
        V0=unit(f[:,k+3:k+6]+V(.052*s,.115*hue,-.094*hue))
        forward=.47*hue*p.arm+.021
        up=unit(combine(U,unit(V(.334*s+.024*hue,-.474-.128*hue,-.536-forward)),.497))
        low=unit(combine(V0,unit(V(.066*s+.044*hue,-.706-.117*hue,.44-.51*hue+.153*skew)),.521))
        idx=9 if s<0 else 15
        up=smooth(up+1.75*a.sway[:,idx:idx+3],.022*hz)
        low=smooth(low+1.93*a.sway[:,idx+3:idx+6],.028*hz)
        target={j-1:r[j-1].copy()}
        arm_vectors(target,s,h,up,low,curl=a.z+.318)
        lag=.021*s-.025
        align_t=lambda d:np.interp(t-d,t,value)
        for z,dt in [(j,lag),(j+1,lag+.035)]:
            r[z]=combine_rot(q.r[z],target[z],align_t(dt))
        prior=tr(q.r[j+1])@q.r[j+2]
        drive=tr(target[j+1])@target[j+2]
        handrot=r[j+1]@combine_rot(prior,drive,align_t(lag+.087))
        fo=unit(mv(r[j+1],L[j+2]))
        result=wrist_cap(s,fo,handrot,.474,.48,.208)
        r[j+2]=combine_rot(q.r[j+2],result,ease(align_t(lag+.028),0.,.3))
        # Solve the clearance measured perpendicular to the current heading,
        # so that turning the corner does not change which side is outside.
        from lower12 import pass_thigh
        neutral={k:tr(ry(h))@r[k]for k in [1,2,3,j-1,j,j+1,j+2,leg(s)]}
        b0=SimpleNamespace(root=np.zeros_like(a.root),r=neutral,zero=a.z,hz=hz)
        pass_thigh(b0,s,smoother(value,.018,.624))
        for k0 in (j,j+1,j+2):r[k0]=ry(h)@neutral[k0]
        target={j+2:r[j+2]}
        fingers(target,j+2,s,.25+.039*np.sin(ph*2.*PI))
        for b in range(j+3,j+18):
            d0=tr(q.r[par[b]])@q.r[b]
            d1=tr(target[par[b]])@target[b]
            r[b]=r[par[b]]@combine_rot(d0,d1,value)
def duck(cfg,debug=False):
    p=CrouchMove(**cfg)if isinstance(cfg,dict)else cfg
    a=setup_low_move(p);carry_low(a);feet_low(a);low_arms(a)
    x=fixq(from_world(a.root,a.r))
    assert np.isfinite(x).all()
    return (x,a)if debug else x

