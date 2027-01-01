"""I2. A passing reach overlays the unmodified gait of the player.
World-space pickups are fixed, never parented to a moving target. Empty
hands pass through the general vicinity at the useful point of a stride."""
from pass_field12 import *
from grip12 import *
from objects12 import flat_room,stand_object,object_offset,stand_table,object_motion
from body12 import Walk,solve
from kin12 import atan_h,lin
@dataclass
class PassBy:
    seconds:float=3.74
    speed:float=1.34
    hz:int=60
    seed:int=7709
    life:float=.92
    phase:float=.133
    gait:str='auto'
    angles:tuple=()
    speeds:tuple=()
    targets:tuple=((1.78,.537,.919),)
    occupied:str='none'
    skill:float=1.
    def closed(self):
        assert 1.26<=self.seconds<=28. and 30<=self.hz<=120
        assert .6<=self.speed<=6.42 and self.gait in ('auto','walk','run','mix','sprint')
        assert .0<=self.life<=1.319 and .0<=self.skill<=1.06
        assert len(self.targets)<=18
        assert self.occupied in ('left','right','none')
        for t,v in self.speeds:assert .6<=v<=6.42
        return self
@dataclass
class Find:
    # A shorter list may specify (time alongside, lateral offset, height)
    # instead of a fixed XYZ for a quick studio setup. These coordinates
    # are frozen before selecting a reach. The walking path stays fixed.
    alongside:float=1.78
    side:float=.527
    height:float=.917
    cancel:float=-1.
    notice:float=-1.
    item:str='orange'
    radius:float=.035
    x:float=None
    z:float=None
    def check(self):
        assert self.item in ('orange','ball')
        assert .026<=self.radius<=.046 and .0<=self.height<=1.381
        assert (self.x is None)==(self.z is None)
        return self
def find_items(p):
    return [(Find(**j)if isinstance(j,dict)else Find(*j)).check()for j in p.targets]
def base_walk(p):
    gait=p.gait if p.gait!='auto' else ('mix'if p.speeds else 'sprint' if p.speed>=4.5 else 'run'if p.speed>=2.158 else 'walk')
    return Walk(seconds=p.seconds,speed=p.speed,hz=p.hz,gait=gait,seed=p.seed,life=p.life,
                phase=p.phase,angles=p.angles,speeds=p.speeds,version='D_multi')
def prepare_pass(p):
    base,s=solve(base_walk(p),True)
    k=s.window;t=s.t[k];hz=p.hz
    # The source of truth for movement is the untouched locomotor clock.
    # Local positions, orientation and full planted feet are left unchanged.
    pre={j:m[k].copy() for j,m in s.world.items()}
    a=SimpleNamespace(p=p,base=base,hz=hz,t=t,zero=t*.0,root=base[:,:3].copy(),heading=s.heading[k],v=s.v[k],
      path=s.path[k],axes=ry(s.heading[k]),pre=pre,r={j:x.copy()for j,x in pre.items()},goals=[],events=[],objects=[])
    return a
def project(a,p):
    # Project a static point onto the path, allowing several turns.
    guess=int(np.clip(round(p.alongside*a.hz),0,len(a.t)-1))
    pos=a.path[guess]+a.axes[guess,:,0]*p.side
    if p.x is not None:pos=np.array([p.x,.0,p.z])
    pos[1]=p.height+p.radius
    delta=pos-a.path
    dist=length(flat(delta))
    nearest=np.argmin(dist+.004*abs(a.t-p.alongside))
    s=1 if dot(delta[nearest],a.axes[nearest,:,0])>=0. else -1
    speed=a.v[nearest]
    run=ease(speed,1.34,3.517)
    layer=pass_model()
    horizon=layer['onset'][0]
    lead=mix(.175,layer['path'][0,1],run)+.042*ease(.623-pos[1],.0,.46)
    eye=dot(delta,a.axes[:,:,2])
    time=a.t[nearest]-lead/speed
    t=a.t;hz=a.hz
    i=np.argmin(np.abs(t-time))
    u=t-t[i]
    width=dot(delta[nearest],a.axes[nearest,:,0])*s
    h=pos[1]
    depth=ease(.942-h,.0,.478)
    low=ease(.597-h,.0,.568)
    high=ease(h,1.103,1.414)
    blocked=(a.p.occupied==('right' if s>0 else 'left'))
    tooFar=width>.75 or width<.243 or (h<.309 and speed>3.85) or (h<.17 and speed>2.05)
    outer=bool(dist[nearest]>.81 or tooFar or blocked)
    if p.x is None and not (.06<=p.alongside<=a.t[-1]+.001):raise ValueError('Object set outside the shot')
    guess=slice(max(0,i-3),min(len(t),i+3))
    # Actual moving arm layers reach their nearest mark in about ten
    # source frames at 30 Hz. Low and slow reaches need more preparation.
    attack=horizon*(.984+.483*(1.-run))+.061*high+.108*depth+.246*low
    leave=.412+.152*(1.-run)+.181*low+.081*depth
    return SimpleNamespace(p=p,s=s,point=pos,near=nearest,i=i,t=t[i],dt=u,width=width,depth=depth,high=high,low=low,
        h=h,lead=lead,speed=speed,run=run,outer=outer,blocked=blocked,attack=attack,leave=leave)
def schedule_goal(a,g):
    t=a.t;s=g.s;p=g.p;dt=g.dt;hz=a.hz
    if p.notice<0.:ar=t*.0+1.
    else:ar=smoother(t,p.notice,p.notice+.176+.047*g.run)
    release=.353+.093*(1.-g.run)
    if p.cancel<0.:cancel=t*.0
    else:cancel=smoother(t,p.cancel,p.cancel+release)
    g.open=ar;g.cancel=cancel
    g.live=ar*(1.-cancel)*(0. if g.outer else 1.)
    g.abort=bool(p.cancel>=.0)
    g.late=bool(p.notice>=.0 and p.notice>g.t-.168)
    g.enter=-g.attack;g.recover=g.leave
    g.lift=smoother(dt,g.enter-.069,-.029)*(1.-smoother(dt,.031,g.recover+.075))
    g.focus=smoother(dt,g.enter-.442,g.enter-.065)*(1.-smoother(dt,-.169-.091*g.run,.394-.047*g.run))
    # Features for the same hand during an unladen step. Decision uses
    # the ordinary gait, never a ground-truth pose from the target action.
    i=g.i;pre=a.pre
    j=leg(s);opp=leg(-s)+2
    e=a.axes[i,:,2];n=s*a.axes[i,:,0]
    thigh=unit(mv(pre[j][i],L[j+1]))
    pitch=np.arctan2(dot(thigh,e),-thigh[1])
    ab=dot(thigh,n)
    step=.5*dot(estimate(a.root,pre,j+2)[i]-estimate(a.root,pre,opp)[i],e)
    phase=dt*(.83+.251*g.run)
    mean,residual=response_curve(phase,g.speed,pitch,ab,step,g.width,g.h-a.root[i,1],g.lead)
    g.expected=mean;g.res=residual
    g.signal=g.live*g.lift
    g.consider=g.focus*ar*(1.-cancel)
def low_step(a,planned=None):
    """Compress the gait vertically without stealing horizontal speed.
    Retain both contact feet and use the original knee plane when possible."""
    from feet12 import bend_chain
    t=a.t;pre=a.pre;r=a.r;axes=a.axes
    total=a.zero.copy();lateral=total.copy();pitch=total.copy()
    a.heels={}
    for g in a.goals:
        up=smoother(g.dt,-g.attack-.236,-.017)*(1.-smoother(g.dt,.018,g.leave+.306))*g.live
        if g.outer:continue
        drop=.132*g.depth+.223*g.low
        total+=up*drop
        pitch+=up*(.293*g.depth+.462*g.low)
        lateral-=up*g.s*(.069*g.depth+.117*g.low)
    a.drop=.452-np.logaddexp(.0,(.452-total)/.019)*.019
    a.drop*=ease(total,.0,.024)
    if not np.any(a.drop>1.e-6):
        a.changed=False
        return
    a.changed=True
    a.root[:,1]-=a.drop
    r[1]=axes@expv(V(pitch,a.zero,lateral))@tr(axes)@pre[1]
    for s,j in zip((-1,1),(69,83)):
        oldhip=estimate(a.base[:,:3],pre,j)
        oldknee=oldhip+mv(pre[j],L[j+1])
        ending=oldknee+mv(pre[j+1],L[j+2])
        oldaxis=unit(ending-oldhip)
        prior=oldknee-oldhip
        plane=prior-oldaxis*dot(prior,oldaxis)[:,None]
        # Near full extension retain the original pole with a gradual,
        # forward bias. A candidate with a pole behind the ankle is not
        # allowed to invert during compression of the moving stance leg.
        bias=unit(mv(axes,V(.18*s+a.zero,a.zero,.973+a.zero)))
        weight=ease(a.drop,.0,.124)
        pole=plane+bias*(.096*weight+.079*ease(a.drop,.103,.302))[:,None]
        p0=a.root+mv(r[1],L[j])
        knee,ank=bend_chain(p0,ending,pole,length(L[j+1]),length(L[j+2]))
        # During a deep moving reach the rear heel must be free to lift
        # before the ankle folds. Keep the original ball of the foot,
        # forward toes and horizontal motion, allowing heel roll.
        heel=j+2
        base=pre[heel];z0=mv(base,EZ)
        toe=ending+mv(base,L[heel+1])
        yaw0=yaw(z0)
        forward=mv(ry(yaw0),EZ)
        pitch0=np.arctan2(-z0[:,1],length(flat(z0)))
        add=a.zero.copy()
        gate=ease(a.drop,.035,.165)
        if np.any(gate>.002):
            for _ in range(3):
                shin=knee-ank
                legTilt=np.arctan2(dot(shin,forward),shin[:,1])
                d=limit(legTilt-pitch0-.416,.0,.924,.072)
                weight=gate*ease(legTilt,.368,.689)
                ideal=d*weight
                # Rolling early makes the loaded leg able to absorb the
                # bend, without stepping again or changing the toe track.
                add=.333*add+.667*smooth(ideal,.073*a.hz)
                add*=ease(a.drop,.0,.069)
                r[heel]=base@xyz(add,.0,.0)
                foot=toe-mv(r[heel],L[heel+1])
                knee,ank=bend_chain(p0,foot,pole,length(L[j+1]),length(L[j+2]))
        if planned is not None:
            add=planned[s]
            r[heel]=base@xyz(add,.0,.0)
            foot=toe-mv(r[heel],L[heel+1])
            knee,ank=bend_chain(p0,foot,pole,length(L[j+1]),length(L[j+2]))
        a.heels[s]=add
        r[j]=align(prior,knee-p0)@pre[j]
        r[j+1]=align(ending-oldknee,ank-knee)@pre[j+1]
    # Ball-of-foot and toe contacts are inherited from locomotion.
def track_blend(seed,want,amount,center):
    """Use one quaternion hemisphere sequence through the handoff.
    A frame-wise shortest path can reverse a pronation near 180 degrees."""
    from kin12 import qtime,quat
    q=qtime(quat(tr(seed)@want))
    if q[center,3]<.0:q=-q
    v=q[:,:3];n=length(v)
    phi=2.*np.arctan2(n,q[:,3])
    return seed@expv(unit(v)*(amount*phi)[:,None])
def moving_elbow(r,a,g,goal,palm,guide,profile,gate,flexion):
    s=g.s;j=wrist(s)-2;hz=a.hz;center=g.i
    origin=estimate(a.root,r,j)
    hand=palm
    for _ in range(4):
        req=goal-mv(hand,profile.origin)
        upper,forearm,elbow,end=aim_joint(origin,req,guide,s,straight=flexion,fold=2.342,fade=.021)
        hand=wrist_cap(s,forearm,palm,.372,.401,.174)
    prevU=r[j];prevL=r[j+1];prevH=r[j+2]
    # Suppress the first rushing swing after collection. The elbow
    # absorbs the return before blending into the next free stride.
    dt=g.dt;z=a.zero
    q=dt*hz
    arm_energy=g.run+smoother(g.speed,1.42,2.774)*.28
    gain=limit(.166+.523*arm_energy,.0,.826,.032)
    lag=smoother(dt,-.035,.236)*(1.-smoother(dt,.283,.796))
    warm=smoother(dt,-g.attack-.314,-g.attack+.033)*(1.-smoother(dt,-.249,-.024))
    w=gain*(lag+.47*warm)
    hi=unit(mv(a.axes,V(s*(.181+.052*g.run)+z,z-.952,z-.178-.139*g.run)))
    lo=unit(mv(a.axes,V(z+s*.086,z-.762+.501*g.run,z+.489+.476*g.run)))
    u0=tr(prevL)@prevH
    prevU=combine_rot(prevU,align(mv(prevU,L[j+1]),hi)@prevU,w)
    prevL=combine_rot(prevL,align(mv(prevL,L[j+2]),lo)@prevL,w)
    prevH=prevL@u0
    nextU=align(mv(prevU,L[j+1]),upper)@prevU
    nextL=align(mv(hand,L[j+2]),forearm)@hand
    delta=tr(nextL)@hand
    # A compact smooth ramp is used where the wrist turns toward the
    # floor. Pronation is shared with the forearm rather than paid at
    # the wrist. Clavicle and free arm remain a gait-dependent layer.
    k=hz*(.05-.002*g.run)
    u=soften(track_blend(prevU,nextU,gate,center),k)
    lo=soften(track_blend(prevL,nextL,gate,center),k)
    rel=soften(combine_rot(tr(prevL)@prevH,delta,gate),k+.003*hz)
    r[j]=u;r[j+1]=lo
    r[j+2]=wrist_cap(s,unit(mv(lo,L[j+2])),lo@rel,.397,.419,.195)
def anchor_torso(a):
    # In a sprint the shoulders are already oscillating rapidly. Recycle
    # part of this motion budget for the reaching hand. Attenuate only
    # the cyclic component in a moving frame; retain run pitch and turns.
    load=a.zero.copy()
    for g in a.goals:
        gate=smoother(g.dt,-g.attack-.199,-.126)*(1.-smoother(g.dt,.128,g.leave+.29))
        energy=.141+.593*g.run+.183*ease(g.speed,3.28,5.47)
        load+=gate*energy*g.live
    load=limit(load,.0,.986,.009)*ease(load,.0,.158)
    a.counter=load
    if load.max()<.0001:return
    out=a.pre.copy()
    for j in (2,3,4,5,6,32):
        local=tr(a.axes)@a.pre[j]
        soft=soften(local,.137*a.hz)
        v=rotvec(soft@tr(local))
        rates=np.array([.385,.547,.715])if j not in (4,5)else np.array([.614,.648,.625])
        out[j]=a.axes@expv(load[:,None]*v*rates)@local
    a.pre=out
def raising(a):
    z=a.zero;t=a.t;pre=a.pre
    up=V(z,z,z);waist=up.copy()
    shoulder={s:up.copy()for s in (-1,1)}
    for g in a.goals:
        q=g.res;s=g.s;u=g.dt
        gate=smoother(u,-g.attack-.168,-.044)*(1.-smoother(u,.048,g.leave+.112))
        ease0=gate*g.live
        path=a.p.skill
        ahead=1.-ease(u,-g.attack*.72,.137)
        swing=2.*ease(u,-.194,.156)-1.
        close=ease(g.width,.407,.625)
        side=.07+.142*close+.317*g.depth+.155*g.low+.524*np.clip(q['incline'],-.114,.129)*path
        lean=.039+.374*g.depth+.653*g.low+.292*np.clip(q['lean'],-.132,.141)*path
        bend=(-.023+.048*g.depth+.027*close)+(.212-.087*g.run)*swing
        bend+=path*(.362*np.clip(q['twist'],-.183,.183)+.182*np.clip(q['chest'],-.138,.159))
        tilt=.192*g.high-.298*g.depth+.071*close
        # Led by chest, the working shoulder comes toward the prop.
        up+=V(lean,bend*s,-s*side)*ease0[:,None]
        waist+=V(.893*lean,.384*bend*s,-s*.974*side)*ease0[:,None]
        shoulder[s]+=V(.012+.131*g.depth,-s*(.124*ahead+.03),s*tilt)*ease0[:,None]
    preR=a.axes
    for _ in range(3):
        for j,k in ((2,waist),(3,up),(6,up+shoulder[-1]),(32,up+shoulder[1])):
            a.r[j]=preR@expv(k)@tr(preR)@pre[j]
        if _==2:break
        # Spend some of the remaining reach on lateral flexion. Observe
        # the unmodified step height at the intended instant. Do not pull
        # the path toward a target or freeze the shoulder at handover.
        for g in a.goals:
            if g.outer:continue
            s=g.s;i=g.i
            span=mv(tr(a.axes[i]),g.point-estimate(a.root,a.r,wrist(s)-2)[i])
            need=limit(length(span)-(.513+.036*g.run),.0,.154,.009)
            gate=smoother(g.dt,-g.attack-.067,-.052)*(1.-smoother(g.dt,.013,g.leave+.112))
            gain=need*gate*g.live
            turn=gain*np.clip(span[2]*3.21,-.96,1.61)
            tilt=gain*np.clip(s*span[0]*7.23,.0,2.93)
            forward=gain*np.clip(-span[1]*4.7,.0,1.93)
            mod=V(forward,-s*turn,-s*tilt)
            up+=mod*.679
            waist+=mod*.694
            shoulder[s][:,2]-=s*forward*.384
    # The centre of the torso need not match the fast hand release.
    # Filter only the additive reach relative to ordinary bank and gait.
    # Oversmoothing the base stream would dull the original sprint.
    for j in (2,3,6,32):
        residual=tr(preR)@a.r[j]@tr(pre[j])@preR
        spin=smooth(rotvec(residual),.088*a.hz)
        a.r[j]=preR@expv(spin)@tr(preR)@pre[j]
    a.up=smooth(up,.086*a.hz)
def aim_pass(a):
    pre=a.pre;r=a.r
    t=a.t;hz=a.hz;axes=a.axes;z=a.zero
    yaw0=z.copy();pitch=z.copy();roll=z.copy();weights=z.copy()
    for g in a.goals:
        # Look along the route again before the item falls behind.
        # The gaze vector deliberately stops turning at the shoulder.
        p0=estimate(a.root,pre,5)
        dx=mv(tr(axes),g.point-p0)
        lat=g.s*dx[:,0]
        yr=np.arctan2(lat,np.maximum(.02,dx[:,2]+.142+.236*g.run))
        phi=limit(yr,-.782,.965-.232*g.run,.084)
        dy=limit(np.arctan2(-dx[:,1],length(flat(dx))),-.422,1.039,.031)
        look=g.consider
        yaw0+=look*g.s*(phi+.126*a.p.skill*np.clip(g.res['gaze'],-.224,.224))
        pitch+=look*dy
        weights+=look
    weight=np.maximum(1.,weights)
    for j,k in ((4,.454),(5,.877)):
        shift=V(k*pitch/weight,k*yaw0/weight,-a.up[:,2]*(-.31 if j==4 else -.221))
        r[j]=axes@expv(smooth(shift,.092*a.hz))@tr(axes)@pre[j]
def opposite(a):
    # Retain the gait swing but let the opposite forearm help with
    # balance and avoid a frozen chest on the first stride after a turn.
    r=a.r;axes=a.axes;pre=a.pre
    for s in (-1,1):
        j=wrist(s)-2
        up=V(a.zero,a.zero,a.zero)
        low=up.copy()
        for g in a.goals:
            if g.s==s:continue
            gate=g.signal
            residual=g.res
            f=a.p.skill
            dz=np.clip(residual['freeZ']*.91,-.084,.116)*f
            x=np.clip(residual['freeX']*.74,-.044,.044)*f
            lift=np.clip(residual['foreLift']*.481,-.157,.172)*f
            out=.096+.252*g.depth+.12*g.low
            up+=V(-.823*dz,.039*s*gate,(out-1.23*x)*s)*gate[:,None]
            low+=V(-2.39*dz-lift,.173*s*g.depth,(out*.693-x)*s)*gate[:,None]
        for k,move in ((j,up),(j+1,low),(j+2,low)):
            r[k]=axes@expv(move)@tr(axes)@pre[k]
        for k in range(j+3,j+18):r[k]=r[par[k]]@tr(pre[par[k]])@pre[k]
def reach_while_moving(a,g):
    s=g.s;t=a.t;u=g.dt;hz=a.hz;z=a.zero;axes=a.axes
    j=wrist(s)-2
    old=a.r
    r={k:v for k,v in old.items()}
    sh=estimate(a.root,old,j)
    profile=shape_at(s,'fruit',g.p.radius,z)
    # Construct a transient interception in the travelling frame. The hand
    # accelerates to the side before the item is alongside and passes behind
    # the shoulder immediately thereafter. No stop at the pickup point.
    data=pass_model()
    d=g.point-a.root
    x=mv(tr(axes),d)
    point=mv(tr(axes),g.point-sh)
    stride=g.speed
    ramp=g.run
    horizon=.216-.083*ramp
    move=np.tanh(u/horizon)
    ahead=np.maximum(.0,-move)
    behind=np.maximum(.0,move)
    lead=data['path'][2]
    early=mix(.231,.06+lead[0]-lead[1],ramp)
    late=mix(.165,-lead[2]*.716,ramp)
    dz=-move*mix(early,late,ease(u,-.05,.147))
    trail=np.clip(g.res['front']-g.res['front'][g.i],-.112,.112)*a.p.skill
    lateral=.112*ahead**2+.212*behind**2
    outward=s*x[g.i,0]+.314*(s*x[:,0]-s*x[g.i,0])-.008-.017*ramp-lateral
    base_x=s*mv(tr(axes),sh-a.root)[:,0]
    minimum=mix(.127+base_x,z+.131,ease(g.depth,.42,.994))
    sx=s*limit(outward,minimum,.782,.031)
    sz=x[g.i,2]+dz+.184*trail
    dy=.038+.038*g.low
    lift=.036+.061*ease(g.h,.812,1.31)
    ht=g.h+.004+.123*g.depth*move**2+lift*ahead**2+.058*behind**2
    # The shoulder, height and arm length decide the reachable arc.
    goal=a.root+mv(axes,V(sx,ht-a.root[:,1],sz))
    d1=mv(tr(axes),goal-sh)
    long=unit(d1)
    horizontal=np.maximum(.08,length(flat(d1)))
    angle=np.arctan2(d1[:,1],horizontal)
    # The bearing is underdetermined for a hand directly below the
    # shoulder. Approach a downward grip continuously from the outside.
    az=np.arctan2(limit(d1[:,0]*s,.071,.887,.041),d1[:,2])
    arc=limit(az,-.336,2.082,.142)
    arc=mix(arc,.883+z,ease(.231-horizontal,.0,.163))
    tilt=limit(angle-.144,-1.12,.415,.117)
    spin=ry(arc*s)@xyz(-tilt,z,z)
    fingers=mv(axes@spin,EZ)
    # Principal direction down. Roll follows the radius as the arm
    # disappears behind the hip, avoiding an inside-out hand.
    roll=.055+.469*behind+.215*ahead
    normal=mv(axes@spin,V(-s*np.sin(roll),-np.cos(roll),z))
    palm=hand_orientation(s,fingers,normal)
    rear=behind*ease(g.h,.343,.746)
    side=unit(V(s*(.046+.182*g.depth-.223*rear)+z,-.532+.382*g.depth+z,-.92+.093*behind-.027*ramp-.214*g.low))
    guide=mv(axes,side)
    weight=smoother(u,-g.attack-.107,-.087)*(1.-smoother(u,.012,g.leave+.105))
    bend=.341+np.clip(g.res['elbow'][g.i]*.411,-.112,.158)*a.p.skill
    bend=bend+(.438+.504*g.run)*smoother(u,-.018,.286)
    moving_elbow(r,a,g,goal,palm,guide,profile,weight,bend)
    # Make cancellation and late selection causal. They affect the
    # envelope after the decision. The original gait continues underneath.
    for k in (j,j+1,j+2):
        old[k]=track_blend(old[k],r[k],g.live,g.i)
    actual=holding_point(old,a.root,s,profile)
    window=length(actual-g.point)+np.abs(u)*.104
    window[np.abs(u)>.187]=np.inf
    if g.abort or g.late:hit=g.i
    else:hit=int(np.argmin(window))
    delta=t-t[hit]
    miss=length(actual[hit]-g.point)
    tolerance=.135+.067*ramp+.038*g.depth
    success=not(g.outer or g.abort or g.late) and miss<=tolerance
    g.actual=actual;g.touch=hit;g.delta=delta;g.gap=miss;g.tolerance=tolerance;g.target=goal
    g.success=success;g.palm=palm
    if success:
        close=ease(delta,-.096+.039*ramp,.066-.021*ramp)
        close*=1.-ease(delta,.317,.579)
    else:close=ease(u,-.111,.089)*.273*(1.-ease(u,.13,.362))
    flex=smoother(u,-g.attack,-.099)*(1.-smoother(u,.181,g.leave+.212))*g.live
    if success:flex=np.maximum(flex,.91*close*g.live)
    g.grip=close*flex
    base=old.copy()
    for k in (j+2,):base[k]=a.fingerBase[k]
    for k in range(j+3,j+18):base[k]=a.fingerBase[k]
    shape_transition(old,s,profile,base,flex,close)
def keep_bottle(a,s):
    z=a.zero;t=a.t;hz=a.hz;axes=a.axes;r=a.r;old=r.copy()
    radius=.033;height=.177
    tilt=.186+.067*np.sin(t*8.4+.826)
    normal=mv(axes@ry(-s*(.517+.081*np.cos(t*6.62))),-EX*s)
    grip,rot=orient_grip(s,'vessel',radius,tilt,EY,normal)
    handled=V(s*(.188+.018*np.cos(t*5.1)),.169+.017*np.sin(t*6.+.31),.249+.019*np.sin(t*7.32))
    # Keep walking bounce but absorb part of the rapid motion at the elbow.
    center=a.root+mv(axes,handled)
    center[:,1]=mix(center[:,1],smooth(center[:,1],.091*hz),.556)
    guide=mv(axes,unit(V(.335*s+z,z-.747,z-.458)))
    hold=bend_pose(r,a.root,s,center,rot,guide,grip,z+1.,hz,bend=.236,soft=.031)
    shape_transition(r,s,grip,old,z+1.,z+1.)
    obj=expv(.436*rotvec(align(EY,hold.axis)))
    a.objects.append(object_motion('随身水瓶',t,hold.point,obj,stand_object('bottle',radius,height)))
    a.bottle=hold.point
    a.carryProfile=grip
def pass_scene(a):
    t=a.t;v=a.path
    w=max(5.,2.*np.abs(v[:,0]).max()+3.)
    scene=flat_room('移动中取物',float(min(-1.,v[:,2].min())-1.2),float(v[:,2].max()+2.5),w)
    for k,g in enumerate(a.goals):
        center=np.broadcast_to(g.point,v.shape).copy()
        angle=a.heading[g.near]+g.s*PI*.5
        pos=g.point+.142*mv(ry(angle),EZ)-g.h*EY
        if g.p.height>.021:
            scene['blocks']+=stand_table(pos,g.p.height,angle,width=.661,depth=.421)
        show=None;gone=None
        prop=stand_object(g.p.item,g.p.radius,2*g.p.radius)
        if g.success:
            j=g.touch;dt=g.delta
            # A small transfer during finger closure, without arresting
            # the arm. Allow the player to move right past the pickup.
            join=(.047-.018*g.run)
            u=smoother(dt,.0,join)
            center=combine(center,g.actual,u)
            gone=t[j]+.221-.073*g.run
            a.events.append(['拿到',t[j]])
        elif g.abort:
            a.events.append(['取消',g.p.cancel])
        elif g.blocked:a.events.append(['手上有东西',g.t])
        else:a.events.append(['错过',g.t])
        if not g.outer and not g.late:
            a.events.append(['转头',max(.0,g.t-g.attack-.271,g.p.notice)])
            if not g.abort or g.p.cancel>g.t-g.attack:
                a.events.append(['伸手',max(.0,g.t-g.attack,g.p.notice)])
                a.events.append(['回到摆臂',min(t[-1],g.t+g.leave if not g.abort else g.p.cancel+.329)])
        g.item=center;g.gone=gone
        a.objects.append(object_motion('拾取物'+str(k+1),t,center,ID,prop,show,gone))
    if a.p.angles:
        a.events.append(['转向',a.p.angles[1][0]])
    a.events.sort(key=lambda v:v[1])
    scene['objects']=a.objects;a.scene=scene
def plan_layer(base,items):
    """Solve one available set of intentions on the same continuous gait.
    This is offline synthesis. Changing intent never asks locomotion for
    a new path, contact phase, start, stop, or speed ramp."""
    from copy import copy
    a=copy(base)
    a.r={j:x.copy() for j,x in base.pre.items()}
    a.root=base.root.copy();a.events=[];a.objects=[];a.goals=[]
    for p in items:
        g=project(a,p);schedule_goal(a,g);a.goals.append(g)
    low_step(a);anchor_torso(a);raising(a);aim_pass(a);opposite(a)
    a.fingerBase=a.r.copy()
    for g in a.goals:
        reach_while_moving(a,g)
        a.fingerBase=a.r.copy()
    if a.p.occupied!='none':keep_bottle(a,1 if a.p.occupied=='right'else -1)
    return a
def history(base,items):
    # Synthesize in order of the actual decisions. Commit to the first
    # pickup at its measured handover frame, not at a guessed duration.
    # A later cancellation never resurrects a stowed item.
    events=[]
    current={}
    from dataclasses import replace
    for n,item in enumerate(items):
        if item.notice<0.:
            current[n]=replace(item,cancel=-1.)
        elif item.notice<base.t[-1]:
            events.append((item.notice,0,n))
        else:
            raise ValueError('The decision to take an object must be within this shot')
        if .0<=item.cancel<base.t[-1]:
            if item.notice>=0. and item.cancel<item.notice:
                raise ValueError('Cannot cancel before the item becomes a target')
            events.append((item.cancel,1,n))
    def from_known():
        return plan_layer(base,[current[k] for k in sorted(current)])
    active=from_known()
    if not events:return active
    for at in sorted({e[0]for e in events}):
        changes=[]
        for stamp,kind,n in events:
            if stamp!=at:continue
            if not kind:
                current[n]=replace(items[n],cancel=-1.)
                changes.append(n)
        before=sorted(k for k in current if k not in changes)
        for stamp,kind,n in events:
            if stamp!=at or not kind:continue
            if n in before:
                old=active.goals[before.index(n)]
                if old.success and base.t[old.touch]<=at:continue
            current[n]=items[n]
            changes.append(n)
        if not changes:continue
        revised=from_known()
        alpha=smoother(base.t,at,at+.201)
        past=base.t<=at
        if revised.changed:
            # A zero-phase smoother on heel lift is allowed within a
            # known movement but must not see past a later decision.
            planned={s:mix(active.heels.get(s,base.zero),revised.heels.get(s,base.zero),alpha)
                     for s in (-1,1)}
            revised.root=base.root.copy()
            low_step(revised,planned)
        for j in (2,3,4,5,*range(6,25),*range(32,51)):
            revised.r[j]=combine_rot(active.r[j],revised.r[j],alpha)
            revised.r[j][past]=active.r[j][past]
        assert np.array_equal(active.root[past],revised.root[past])
        active=revised
    # Reattach the objects to the actual blended arms.
    if active.objects:
        s=1 if active.p.occupied=='right'else -1
        grip=active.carryProfile
        active.bottle=holding_point(active.r,active.root,s,grip)
        orientation=expv(.436*rotvec(align(EY,mv(active.r[wrist(s)],grip.axis))))
        obj=active.objects[0]
        active.objects[0]=object_motion(obj['name'],active.t,active.bottle,orientation,obj['blocks'])
    for g in active.goals:
        profile=shape_at(g.s,'fruit',g.p.radius,active.zero)
        g.actual=holding_point(active.r,active.root,g.s,profile)
        g.gap=float(length(g.actual[g.touch]-g.point))
        if g.gap>g.tolerance:g.success=False
    return active
def pass_by(cfg,debug=False):
    p=PassBy(**cfg) if isinstance(cfg,dict)else cfg
    base=prepare_pass(p.closed())
    a=history(base,find_items(p))
    pass_scene(a)
    x=fixq(from_world(a.root,a.r))
    # Identical pelvis track and leg curves, including turns and
    # externally commanded speed changes.
    x[:,[0,2]]=a.base[:,[0,2]]
    if not a.changed:
        x[:,:7]=a.base[:,:7]
        for k in (69,70,71,72,83,84,85,86):
            off=3+4*ids.index(k)
            x[:,off:off+4]=a.base[:,off:off+4]
    assert np.isfinite(x).all()
    return (x,a)if debug else x
