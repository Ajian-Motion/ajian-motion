"""S5 | direction- and speed-sensitive balance recovery.
The amplitude is a goal for transient horizontal speed, not an impulse in
physical units. The response field controls timing and upper-body effort;
the support planner chooses the feet from the actual stance and velocity.
"""
from recover_field12 import *
from rest12 import Idle,standing
from reach12 import *
from kin12 import ground,sole_area
from blocks12 import ledges,box
@dataclass
class Recover:
    peak:float=.924
    direction:float=76.
    width:float=.206
    stagger:float=.051
    weight:float=.0
    contact:int=0
    arm:float=1.
    life:float=.867
    tempo:float=1.
    before:float=.935
    after:float=1.44
    seed:int=724
    hz:int=60
    def closed(self):
        if not .08<=self.peak<=3.12:raise ValueError('peak is the intensity control in m/s')
        if not .147<=self.width<=.316 or abs(self.weight)>.059 or abs(self.stagger)>.215:raise ValueError('stance')
        if self.contact not in [-1,0,1]:raise ValueError('contact')
        assert .0<=self.life<=1.17 and .79<=self.tempo<=1.21 and .701<=self.arm<=1.309
        assert .44<=self.before<=8. and .73<=self.after<=10.98 and 30<=self.hz<=120
        return self
def initial_foot(s,p):
    return np.array([.5*s*p.width,0.,-.043+.5*s*p.stagger])
def plan_recovery(p):
    theta=wrap(p.direction*RAD)
    axis=mv(ry(theta),EZ)
    magnitude=p.peak
    params=predict_recovery(theta,magnitude)
    lateral=abs(axis[0]);fore=axis[2]
    inward=1. if axis[0]>=0 else -1.
    side=ease(lateral,.44,.88)
    sideways=lateral>.69
    # A stance supplies varying room for an impulse. Project both feet
    # on the direction of travel, then add a finite edge of sole.
    center=p.weight*EX
    feet0={s:initial_foot(s,p)for s in (-1,1)}
    toe=max(dot(axis,q+.043*EZ-center)for q in feet0.values())
    margin=max(.059,toe+.029*lateral+.086*abs(fore))
    shift=magnitude*np.sqrt(.849/9.81)*.892
    d0=max(0.,float(params['distance']))
    # The measured response regression describes only moving recoveries.
    # Retain both planted feet when angular transfer suffices.
    planted=shift<margin*.963
    strength=ease(magnitude,.23,2.66)
    direct1=np.sign(dot(axis,feet0[1]-feet0[-1])-.65*p.weight)
    sign=int(p.contact or (inward if sideways else (direct1 or 1)))
    if planted:
        n=0;D=.0
    else:
        D=np.clip(.953*d0+.21*margin,.131,2.067)
        if sideways and sign!=inward:sign=int(inward)
        if D<(.273-.029*side):
            n=1
        elif D<.735-.181*side:
            n=2
        elif D<1.149-.062*side:n=3
        elif D<1.938+.048*side:n=4
        else:n=5
    # Turn mostly with the chest on the first catch. Finish in a
    # slightly staggered stance instead of mechanically returning to neutral.
    facing=theta if fore>-.463 else wrap(theta+np.pi)
    turn=np.clip(facing,-1.384,1.384)*ease(lateral,.343,.836)*ease(D,.458,1.072)
    final=np.clip(.689*turn+.16*axis[0]*ease(D,.218,1.032),-1.131,1.131)
    if n<=1:final=0.
    # The first impulse has to be supplied: most captures begin after
    # it has occurred. Initial velocity blends into the measured recoil.
    tp=np.clip(params['land']-.048*(magnitude-.8),.218,.37)+.051
    interval=.346-.081*strength
    catchGain=strength*ease(D,.633,1.45)
    if n>=4:interval*=.902+.061*catchGain
    tp=(tp if n<4 else tp-.061)/p.tempo
    tp+=.063*catchGain/p.tempo
    if n==1:tp=.396/p.tempo
    if n==0:tp=.234/p.tempo
    rng=np.random.default_rng(p.seed+651)
    delays=np.array([interval*(1.+(.14 if j==n-1 else -.036)+.029*np.tanh(rng.normal())*p.life)for j in range(1,n)])/p.tempo
    anchors=np.r_[tp,tp+np.cumsum(delays)] if n else np.array([tp])
    last=anchors[-1]
    total=max(last+.41/p.tempo,.67/p.tempo if not n else 1.08/p.tempo)
    hz=p.hz
    t=np.arange(-round(p.before*hz),round((total+p.after)*hz)+1)/hz
    # Heavily damped speed envelope. A broad crest gives the arms time
    # to balance before the second foot catches the body.
    end=np.clip(last+.19/p.tempo,.64/p.tempo,1.73/p.tempo)
    if not n:end=.524/p.tempo
    attack=(.243-.067*strength)/p.tempo
    onset=(.0+.019*(1.-strength))/p.tempo
    pace=smoother(t,onset,attack)*(1.-smoother(t,end*(.315+.133*strength),end))
    norm=integrate(pace,t);ramp=norm/max(.013,norm[-1])
    x0=smoother(t,.018,tp+.047)*(1.-smoother(t,tp+.079,total+.28))
    crest=smoother(t,.021,tp+.064)*(1.-smoother(t,max(tp+.153,last-.13),total+.21))
    # Orient each footprint at touchdown in the task frame.
    target=axis*D
    R=ry(final)
    last_leg=int(sign if n%2==1 else -sign)
    fin_width=min(.461,p.width+.034+.168*strength)
    step_out=.133+.296*strength
    if lateral>.685:step_out=.077+.089*strength
    dz=-last_leg*(1 if fore>-.463 else -1)*step_out
    dest={s:target+mv(R,np.array([.5*s*fin_width,.0,-.043+.5*s*dz])) for s in (-1,1)}
    if n==0:dest=feet0.copy()
    if n==1:
        dest[-sign]=feet0[-sign]
        dest[sign]=feet0[sign]+axis*min(.391,D*1.433)+EX*sign*.021
        target=.5*(dest[1]+dest[-1])+.043*EZ;dz=dest[1][2]-dest[-1][2];fin_width=dest[1][0]-dest[-1][0]
    plan=[];last_foot=feet0.copy()
    for j in range(n):
        s=sign*(-1)**j
        hit=anchors[j]
        if j==0:lift=max(.043/p.tempo,hit-(.286-.022*strength+.053*catchGain)/p.tempo)
        else:
            # Leave a long trail step free to roll off its toe a little
            # earlier. A planted rear foot otherwise snaps the knee straight
            # on the approach to the first catch.
            lead=.053*catchGain*(1. if j==1 else .362)
            lift=anchors[j-1]-(.037+.019*strength+lead)/p.tempo
        if j>=n-2:point=dest[s].copy()
        else:
            prog=np.interp(hit+interval*.36/p.tempo,t,ramp)
            # Plan two distinct lanes in the direction of recovery. A
            # lateral crossover must pass on the free side of the planted
            # leg even when the final footfall points partly backwards.
            lane_angle=facing*ease(lateral,.335,.858)
            local=mv(ry(lane_angle),EX)
            adv=axis*D*prog
            if j==0:adv+=axis*(.113+.054*side)*catchGain
            elif j==1:adv+=axis*(.024+.014*side)*catchGain
            lane=.104+.053*strength+.052*side
            point=adv+local*s*lane-.038*EZ
            if n==3 and side>.55 and D<.731:
                point[0]=dest[-sign][0]+sign*.188
                point[2]=dest[-sign][2]+np.clip(-.18*fore,-.129,.139)
        # Keep the new plant away from the other foot near an oblique catch.
        other=last_foot[-s]
        sep=length(flat(point-other))
        if sep<.186:
            v=unit(point-other+EX*.091*s)
            point=point+v*(.192-sep)
        span=length(flat(point-last_foot[s]))
        yaw0=final+.121*s
        if j<n-2:yaw0=turn*(.816 if j==0 else 1.)+.118*s
        plan.append(dict(s=s,start=lift,stop=hit,at=point,from_=last_foot[s],yaw=yaw0,dist=span,no=j))
        last_foot[s]=point
    # Initial release and final recovery are outside the fitted recording.
    phase=np.interp(t,[.047, tp+.101, max(tp+.263,last+.173),total+.19],[.0,.28,.76,1.])
    effort=min(1.08,.267+.211*magnitude+.298*ease(shift,.095,.253))
    if n<2:effort=.169+.741*min(.732,magnitude)
    latent=rng.normal(size=6)
    latent*=np.clip(1.9/max(length(latent),.03),0.,1.)*.716*p.life
    raw=recover_phase(phase,theta,magnitude,latent,sign)
    return SimpleNamespace(p=p,t=t,hz=hz,theta=theta,axis=axis,side=side,signed=inward,strength=strength,speed=magnitude,
        effort=effort,rng=rng,n=n,lead=sign,stance=feet0,feet0=feet0,bnd=dest,param=params,
        edge=margin,capture=shift,anchors=anchors,steps=plan,tau=phase,raw=raw,
        first=tp,last=last,total=total,finish=end,final=final,extent=D,width=fin_width,dz=dz,ramp=ramp,crest=crest,
        goal=target,energy=pace,broaden=x0,turn=turn,facing=facing)
def prepare(a):
    t=a.t;p=a.p;hz=p.hz;dur=t[-1]-t[0]
    q=Idle(seconds=dur,hz=hz,stance=p.width,stagger=p.stagger,support=p.weight,life=p.life,seed=p.seed,arm=p.arm)
    x,quiet=standing(q,True)
    a.rest=quiet
    a.rest_x=x
    a.incoming=b0=fk(x)[1]
    a.hips=x[:,:3].copy()
    a.foot_angle={s:k['yaw'][0] if np.ndim(k['yaw']) else k['yaw'] for s,k in zip((-1,1),quiet.feet)}
    a.r={0:b0[0]}
    # Changes that are shared with the idle model may continue to play
    # after the step. The load affects the phase and resting posture.
    target=ry(a.final)
    pose=ry(a.final*a.ramp)
    initial=x[:,:3].copy()
    a.heading=a.final*a.ramp
    c=mv(pose,initial)
    d=combine(c,c+a.goal,a.ramp)
    a.home=d
    a.quiet_r={k:pose@m for k,m in b0.items()}
    a.quiet_r[0]=b0[0]
def plan_feet(a):
    feet=[];t=a.t;p=a.p;step_side=a.lead
    v=a.speed;drive=a.strength
    for s in (-1,1):
        the=a.feet0[s]
        point=np.broadcast_to(the,(len(t),3)).copy()
        yaw=t*0.+a.foot_angle[s]
        roll=np.zeros_like(t);up=roll.copy();toe=roll.copy()
        swing=roll.copy();planted=1.+swing
        for step in a.steps:
            if step['s']!=s:continue
            t0=step['start'];t1=step['stop'];h=t1-t0;d=step['dist']
            u=(t-t0)/h
            depth=step['at'][2]-step['from_'][2]
            forward=np.tanh(depth/.237)
            force=ease(d,.083,1.27)
            move=smoother(u,-.031,.977)
            point+=move[:,None]*(step['at']-step['from_'])
            arc=np.sin(.5*PI+.5*PI*np.clip(2.*u-1.,-1.,1.))**2
            # A corrective reach usually lifts only a little, but with
            # more speed the trailing heel must fold towards the thigh.
            y=.035+.109*force*(.8+.29*drive)
            up+=y*arc
            approach=step['no']==0
            support=step['no']>0 and a.n>=3
            peak=.164+.73*force
            start=-min(.365,.118/h)
            roll0=peak*forward*knot(u,(start,.0),(-.04,.372),(.278,1.),(.553,.527),
                  (.856,-.203),(1.,-.141),(1.24,.0),soft=.016,hz=p.hz)
            roll+=roll0
            toe+=roll0*(.48+.412*arc)
            swing+=arc
            planted*=1.-smoother(u,-.02,.227)*(1.-smoother(u,.789,1.018))
            yaw=mix(yaw,step['yaw'],move)
            # Detour in the sagittal direction when crossing the other leg.
            normal=mv(ry(a.facing*ease(a.side,.03,.75)),EX)
            local=s*(.036+.061*force+.031*a.side)*normal
            point+=arc[:,None]*local
        pitch=roll
        h,ds=rocker(pitch,toe)
        ank=point+V(np.sin(yaw)*ds,h+up,np.cos(yaw)*ds)
        knee=yaw+.068*s*(a.crest+a.strength*swing)
        feet.append(dict(s=s,j=leg(s),ank=ank,p=pitch,toe=toe,pole=knee,yaw=yaw,base=point,height=up,swing=swing,planted=planted))
    a.feet=feet
def response_body(a):
    t=a.t;hz=a.hz;f=a.feet
    p=a.p;u=a.tau;raw=a.raw;energy=a.effort;k=a.strength
    j=1 if a.lead>0 else 0
    phase=a.tau;crest=a.crest
    S=lambda v,l,r:smoother(v,l/p.tempo,r/p.tempo)
    def shift(x,d):return np.interp(t-d,t,x)
    # Angular response is independent from translation. A moderate bump
    # can be absorbed by a knee, a free arm and a returning lateral lean.
    amp=.47+.45*k
    if not a.n:amp=.16+min(.34,.64*a.speed)
    load=energy*S(t,-.014,.149)*(1.-smoother(t,a.last+.098,a.total+.33))
    delay=energy*S(t,.021,.221)*(1.-smoother(t,a.last+.134,a.total+.418))
    response=energy*S(t,-.019,.178)*(1.-smoother(t,a.last-.038,a.total+.182))
    a.load=load
    foot_press=0.*t
    rebound=0.*t
    counter=0.*t
    for step in a.steps:
        hit=step['stop']
        early=step['start']
        force=ease(step['dist'],.17,1.17)
        contact=np.exp(-((t-hit-.07)/(.126+.033*(1.-k)))**2)
        foot_press+=contact*(.011+.051*force)
        pulse=np.exp(-((t-hit+.073)/.158)**2)
        counter+=step['s']*pulse
        rebound+=step['s']*contact
    if not a.n:foot_press=.018*a.crest
    basis=a.axis
    ef=energy
    # Recover a small overshoot past the new support. When the feet stay
    # planted, all lateral displacement must turn around over that base.
    reach=(.021+.047*k)*a.crest
    if a.n:reach+=.049*ef*np.exp(-((t-a.last+.034)/.184)**2)
    else:reach=a.crest*min(a.edge*.692,.147*a.speed)
    base=a.home.copy()
    base+=basis*reach[:,None]
    ease_in=(.012+.023*k)*response
    base[:,0]+=ease_in*(.71*rebound-.296*counter)
    # Estimate weight-bearing posture and lean from measured recovery.
    y=raw[:,0]
    prior=limit(.89-y,.001,.268)
    peak=.032*energy+prior*(.685-.098*k)
    base[:,1]-=load*peak+.816*foot_press
    aim=smoother(t,.012,.397)*(1.-smoother(t,a.last-.126,a.total+.232))
    heading=a.heading
    twist=.24*raw[:,1]+.101*counter+.78*aim*(a.turn-heading)
    chest=.416*raw[:,2]-.147*counter+.608*aim*(a.turn-heading)
    pitch=limit(.569*raw[:,3]+.19*basis[2]+.059+.096*k,-.423,.905)
    lurch=.322*basis[0]+.396*raw[:,4]+.099*counter
    if not a.n:
        pitch=.435*basis[2]+.052+.13*raw[:,3]
        lurch=.426*basis[0]+.261*raw[:,4]
    # Increase the lateral stretch at the initial catch and follow it
    # with a lighter rebound in the gap before the next foot takes over.
    react=np.exp(-((t-a.first-.102)/.193)**2)-.409*np.exp(-((t-a.first-.453)/.255)**2)
    pitch+=k*(.085*basis[2]+.087)*react
    lurch+=k*(.179*basis[0]+.215*a.lead)*react
    chest+=.148*k*a.lead*react
    if a.n<=1:
        gain=1.-.352*(1.-k)
        pitch=(.289*basis[2]+.108+.105*raw[:,3])*gain
        lurch=.386*basis[0]+.177*raw[:,4]+.101*counter
    # Backward acceleration carries the torso beyond the stance. Flexion
    # belongs to the later catch. Preserve that change of sign over the
    # first two contacts even if the mean response is already forward.
    backward=ease(-basis[2],.407,.954)
    if a.n>1:
        before=np.exp(-((t-a.first+.045)/(.203+.065*k))**2)
        pitch-=(.287+.378*k)*before*backward
        pitch+=.086*k*backward*np.exp(-((t-a.first-.497)/.227)**2)
        chest*=1.-.246*backward
        if a.n==2:
            lurch+=.252*basis[0]*before
            pitch*=1.-.26*a.side
    roll=.075*rebound+.119*lurch
    lift=.219*lurch-.141*counter
    gaze=.244*basis[0]+.341*raw[:,5]-.028*counter
    # The field contains world yaw even when only one foot is planted.
    # As the hips turn, let the eyes seek the escape direction earlier.
    if a.n>=3:
        pivot=a.side*(.346+.421*k)
        arc=S(t,.039,.322)*(1.-smoother(t,a.last-.172,a.total+.038))
        gaze=mix(gaze,a.turn*.88-a.heading+.061*counter,pivot*arc)
        twist-=.21*pivot*(a.turn-a.heading)*S(t,.066,.21)*(1.-S(t,.22,.56))
    neck=.444*pitch+.392*raw[:,6]+.081
    # Continue through the braking support with some overshoot in head
    # and free arm. Releasing them all at the same instant looks mechanical.
    h=heading
    q=spine(h,pitch,pitch*.706-.021,twist,chest,roll,lift,lurch,
         view=neck,gaze=gaze,head_roll=-.649*lurch)
    c={1:response,2:load,3:load,4:delay,5:delay,6:load,32:load}
    for z in q:
        value=combine_rot(a.quiet_r[z],q[z],c[z])
        a.r[z]=soften(value,.031*hz)
    a.counter=counter;a.rebound=rebound;a.base=base.copy()
    a.root=base
    # A small reach debt may map to many degrees of extension as a knee
    # approaches straight. Lower the pelvis around the actual support
    # before that point. No clipping of individual knee velocities.
    debts=[]
    for rel in a.feet:
        j=rel['j'];d=base+mv(a.r[1],L[j])-rel['ank']
        reach=length(L[j+1])+length(L[j+2])-.023
        debts.append(d[:,1]-np.sqrt(np.maximum(.061,reach**2-length(flat(d))**2)))
    v=np.maximum(*debts)
    payment=envelope(v,.063*hz,.006)*smoother(t,.088,.188)*(1.-smoother(t,a.last+.021,a.total+.247))
    a.root[:,1]-=.82*payment
    a.pay=legs_from_anchors(a.root,a.r,a.feet,hz,min_angle=.148,soft=.081)
    a.reserve=payment
def response_arms(a):
    t=a.t;p=a.p;hz=a.hz;raw=a.raw;k=a.strength
    axis=a.axis
    for s,hand in [(-1,7),(1,13)]:
        j=wrist(s)-2;w=j+2
        # Work in the facing frame. A modest delay between the arms remains
        # even if the disturbance is exactly fore/aft.
        opening=1 if s==a.lead else 0
        lead=(.072 if opening else -.059)if a.n<=2 else (.036 if opening else -.041)
        shift=lambda x:sample(t,x,t+lead)
        fh=shift(raw[:,hand:hand+3])
        lo=shift(raw[:,hand+3:hand+6])
        f=shift(a.counter)
        side=axis[0]*s
        pace=a.speed
        # Mean arm motion cancels the free-hand swing in symmetric tasks.
        # Restore its measured reach in relation to the current support.
        strength=(.623+.403*k)*p.arm
        fw=V(s*(.299+.286*k+.079*s*f),-.713-.088*f*s,-.18+.372*f*s-.18*axis[2])
        fl=V(s*(.265+.29*k+.165*s*f),-.245+.174*f*s,.647-.323*axis[2]+.413*f*s)
        upper=.64*fh+.36*fw
        lower=.628*lo+.372*fl
        early=np.exp(-((t-a.first-.076*opening)/.192)**2)
        relay=np.exp(-((t-a.first-.425)/.255)**2)
        # Separate the thrown counterweight from the braking hand.
        # This also prevents a mirror-averaged, perfectly symmetrical reach.
        swing=(1.-2.*opening)*(.13+.61*k)*early
        other=(2.*opening-1.)*.522*k*relay
        braking=np.exp(-((t-a.first-.159)/.16)**2)*k
        # The upper arm carried outside the support stays high until
        # the braking foot lands. The near hand tucks then reaches again.
        upper[:,1]+=(.281-.319*opening)*braking
        lower[:,1]+=(.382-.313*opening)*braking
        lower[:,2]+=(.259+.11*opening)*relay*k
        upper[:,0]-=s*.179*relay*k*opening
        lower[:,0]-=s*.221*relay*k*opening
        upper[:,2]+=swing+other
        lower[:,2]+=.304*swing+.377*other
        upper[:,1]+=.211*early+.188*k*(1.-opening)*early
        lower[:,1]+=.32*swing+.198*k*relay
        lower[:,0]+=s*(.11+.268*k)*early*(.25+1.-opening)
        outward=np.clip(s*upper[:,0],.114,.73)
        upper[:,0]=s*(outward+.052*strength)
        upper[:,1]+=.247*strength*(.394+np.abs(f))-.095*side
        upper[:,2]+=.24*s*f-.033
        lower[:,0]+=s*.112*strength
        lower[:,1]+=.18*strength*f*s-.056*side
        lower[:,2]+=.153*f*s
        # Very small recovery uses a shorter compensating gesture.
        up=unit(smooth(upper,.052*hz));low=unit(smooth(lower,.058*hz))
        # Preserve an elbow bend when a free arm straightens.
        tilt=perpendicular(low,up)
        guard=safeaxis(tilt,up,EZ-.335*EX*s)
        ang=angle(up,low)
        use=limit(ang,.269,2.24,.068)
        low=up*np.cos(use)[:,None]+guard*np.sin(use)[:,None]
        target={j-1:a.r[j-1]}
        arm_vectors(target,s,a.heading*.63,up,low,curl=.18+0.*t)
        # Rotate the palm down and away, then roll it back in the same
        # order as the release of the shoulder. Do not force its direction.
        prev=unit(mv(target[j+1],L[j+2]))
        long=unit(prev+.117*EZ-.043*EY)
        norm=unit(V(-.392*s+.218*axis[0]+.0*t,-.711+.081*f,.265-.18*axis[2]+.173*f*s))
        alt=hand_orientation(s,long,norm)
        target[w]=wrist_cap(s,prev,combine_rot(target[w],alt,.468),.478,.554,.286)
        alpha=(a.effort*.967+.138*a.strength)*p.arm
        amp=limit(np.full_like(t,alpha),0.,1.018,.031)
        enter=.197+.042*(1.-k)-lead*.754
        start=.008-lead*.162
        end=a.last-.042-lead
        finish=a.total+.262-.9*lead+(.069+.17*opening)*k
        left=smoother(t,start,enter)*(1.-smoother(t,end,finish))
        for q in (j,j+1):
            lag=(q-j)*.034
            fade=np.interp(t-lag,t,left)*amp
            value=combine_rot(a.quiet_r[q],target[q],fade)
            a.r[q]=soften(value,.041*hz)
        # Blend in forearm space so the wrist cannot take a different
        # half-turn when reaching behind the balance axis.
        rest_hand=tr(a.quiet_r[j+1])@a.quiet_r[w]
        goal=tr(target[j+1])@target[w]
        handrot=a.r[j+1]@combine_rot(rest_hand,goal,np.interp(t-.067,t,left)*amp)
        low=unit(mv(a.r[j+1],L[w]))
        a.r[w]=wrist_cap(s,low,soften(handrot,.036*hz),.482,.477,.274)
        grip=mix(.32,.094,np.interp(t-.019,t,left)*amp)
        # The hand lags the free arm instead of riding its axis.
        ahead=shift(f)*a.effort
        enter=smoother(t,.046,.244)
        energy=amp*enter*(1.-smoother(t,a.last+.018,a.total+.291))
        wave=(.146*early+.133*s*relay-.134*a.rebound*s)*energy
        norm=palm_directions(s,a.r[w])[1]
        direction=unit(mv(a.r[j+1],L[w]))
        a.r[w]=wrist_cap(s,direction,expv(unit(cross(norm,direction))*wave[:,None])@a.r[w],.48,.506,.298)
        fingers(a.r,w,s,grip)
def recover(cfg,debug=False):
    p=Recover(**cfg) if isinstance(cfg,dict)else cfg
    a=plan_recovery(p.closed())
    prepare(a)
    plan_feet(a);response_body(a);response_arms(a)
    x=fixq(from_world(a.root,a.r))
    assert np.isfinite(x).all()
    a.relative=a.t.copy()
    a.onset=-a.t[0];a.t=a.t-a.t[0]
    a.scene=None
    if debug:return x,a
    return x

