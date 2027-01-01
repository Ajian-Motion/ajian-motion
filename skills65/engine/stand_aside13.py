"""Weight shift and stance for an oblique table reach with an empty hand.
The small unweighting belongs to the approach and its return. A late
shoulder reversal must not whip an arm behind a body still facing sideways."""
from table_reach13 import *
@dataclass
class SideTable(TableReach):
    stance:float=.962
    weight:float=.864
    separate:float=.931
    curve:float=.927
    inward:float=.668
    elbow:float=.834
    rest:float=.755
    close_in:float=.713
    edge:float=.691
    restore:float=.889
    def closed(self):
        super().closed()
        if any(not .0<=k<=1. for k in (self.stance,self.weight,self.separate,self.curve,self.inward,self.elbow,
                      self.rest,self.close_in,self.edge,self.restore)):
            raise ValueError('Reaching response must be a fraction')
        return self
def high_table(a):
    return ease(a.p.height,.806,1.164)
def side_amount(a):
    return high_table(a)*ease(a.az,.496,1.216)
def unweight(a):
    q=a.p;t=a.t;wide=side_amount(a);H=high_table(a)
    if H<1.e-5:return
    u=a.dt/a.back;v=a.dt/a.d
    # A pre-existing approach step has its own timing and yaw.
    opening=wide*q.stance*(1.-ease(a.step,.0,.106))
    if q.step=='still':opening=.0
    a.sideOpening=opening
    load=smoother(v,-1.268,-.586)
    leave=smoother(u,.329,1.072)
    wait=load*(1.-leave)
    shift=4.*load*(1.-load);recover=4.*leave*(1.-leave)
    if opening>1.e-6:
        f=a.feet[1]
        position=f['ank']
        pivot=mv(ry(f['yaw']),EZ)*.029
        d=opening*wait
        yaw_change=d*(.353+.152*ease(q.height,1.,1.38))
        roll=.063*opening*(shift+recover)
        point=position-pivot+mv(ry(yaw_change),pivot)
        # The leading heel unloads at mid-step. The toe gets a little
        # more clearance as the foot turns outward.
        air=(.024*shift+.021*recover)*opening
        point+=V(.046*d,air,.014*d)
        f['yaw']=f['yaw']+yaw_change
        f['p']=f['p']-roll
        f['toe']=f['toe']-roll*.73
        f['pole']=f['pole']+.463*yaw_change
        f['ank']=point
    # Separate shoulder and pelvis timing. Keep room for an elbow to
    # travel back as the rib cage begins to face forward again.
    active=smoother(v,-1.116,-.176)*(1.-smoother(u,.129,1.019))
    lead=smoother(v,-1.195,-.626)*(1.-smoother(v,-.594,-.057))
    trail=smoother(u,-.014,.367)*(1.-smoother(u,.389,1.019))
    spread=q.separate*wide
    bp=a.nominal
    bp.waist-=spread*(.286*active+.124*lead-.114*trail)
    bp.spin-=spread*(.087*active+.334*trail)
    # The unweighted side may lift. Move mass into the opposite leg
    # before touching the floor and settle onto the new stance.
    stance=H*q.weight*(.22+.364*a.sideStep+.414*wide)
    rise=smoother(v,-.61,-.103)*(1.-smoother(u,.04,.584))
    dip=smoother(v,-1.297,-.874)*(1.-smoother(u,.683,1.211))
    support=opening*q.weight
    bp.root+=V((-.037*lead-.022*recover+.013*wait)*support,
        stance*(-.027*dip+.02*rise)-(.012*shift+.011*recover)*support,
        support*(.014*rise+.012*trail))
    bp.roll-=support*(.021*wait+.014*trail)
    hip_and_chest(a,a.adjustment)
    calibration(a)
def close_direction(a,u,n0,n1,arm,side,high):
    # Upper arm, wrist and elbow always move in the same body frame.
    # A surface on the right is not a forward-facing surface. The arm
    # opens just enough for the fingers to leave, then comes down in
    # the front half of the body.
    q=a.p
    phi0=np.arcsin(np.clip(n0[1],-1.,1.))
    phi1=np.arcsin(np.clip(n1[:,1],-1.,1.))
    y0=float(yaw(n0));y1=phase_wrap(yaw(n1),u,1.045)
    u0=.169+.092*high-.071*side
    through=mix(ease(u,u0,1.093),smoother(u,u0-.087,1.24),.421)
    if not a.placing:
        through=ease(u,.17,1.054)
    arc=smoother(u,-.019,.262)*(1.-smoother(u,.271,.596))
    down=mix(phi0,phi1,through)+(.089+.034*high+.024*side)*arc
    # Towards the front when releasing an item at the side. At a high
    # shelf ahead, the path also needs to swing around the near lip.
    sweep=mix(ease(u,.0,.478),smoother(u,-.037,.529),.547)
    release=smoother(u,.521-.122*side,1.129)
    out=.519+.197*q.inward
    wanted=y0+.433+.014*high
    want_side=mix(.671,.934,q.inward)
    aim=mix(wanted,want_side,side)
    if not a.placing:
        aim=mix(max(y0+.342,.632),.814,side)
    aim=np.clip(aim,-.19,1.178)
    spin=mix(y0,aim,sweep)
    spin=mix(spin,y1,release)
    return V(np.sin(spin)*np.cos(down),np.sin(down),np.cos(spin)*np.cos(down))
def empty_limb(a,routine=None):
    p=a.p;r=a.r;t=a.t;i=a.grasp
    H=high_table(a);side=side_amount(a)
    impact=H*p.curve
    if impact<=.001:return
    # Time runs from the actual contact to a quiet arm pose. For lifting
    # an object the curve is traversed in the approach direction.
    u=(a.dt/a.back if a.placing else -a.dt/a.d)
    y0=mv(r[33][i],L[34]);z0=mv(r[34][i],L[35])
    y1=mv(a.pre[33],L[34]);z1=mv(a.pre[34],L[35])
    start=y0+z0;end=y1+z1
    n0=unit(start);n1=unit(end)
    A=length(y0);B=length(z0)
    b0=angle(y0,z0)
    end_bend=angle(y1,z1)
    peak0=.67+.52*b0+.286*p.elbow+.256*side
    peak=np.clip(peak0,1.074,2.212)
    if not a.placing:peak=np.clip(peak-.117,1.255,1.96)
    bend=mix(b0,max(peak,b0+.015),ease(u,.0,.453))
    bend=mix(bend,end_bend,mix(ease(u,.316,1.089),smoother(u,.157,1.201),p.rest))
    if routine is not None:bend,direction=routine(a,u,n0,n1,b0,end_bend,side,H)
    arm=np.sqrt(np.maximum(.01,A*A+B*B+2.*A*B*np.cos(bend)))
    if routine is None:direction=close_direction(a,u,n0,n1,arm,side,H)
    start_pole=mv(align(n0,direction),projected(y0,n0))
    end_pole=mv(align(n1,direction),projected(y1,n1))
    turn=ease(u,.014,1.004)
    pole=mv(rotate_toward(start_pole,end_pole,direction,turn,u),start_pole)
    # Let gravity lower the elbow while the hand remains in front of
    # the shoulder. Recede from this preference near a vertical arm.
    sink=projected(-EY,direction)
    wave=smoother(u,.023,.373)*(1.-smoother(u,.528,.938))
    fall=p.close_in*(.482+.321*side)*wave*ease(length(cross(direction,-EY)),.324,.939)
    pole=mv(rotate_toward(pole,sink,direction,fall,u),pole)
    reach=(arm*arm+A*A-B*B)/(2.*arm)
    upper=reach[:,None]*direction+pole*np.sqrt(np.maximum(.0,A*A-reach**2))[:,None]
    lower=arm[:,None]*direction-upper
    lag=smoother(u,.016,1.08)
    r0=tangent_roll(a.pre[33],r[33][i],L[34],unit(upper),lag,u)
    r1=tangent_roll(a.pre[34],r[34][i],L[35],unit(lower),lag,u)
    wrist_rel=tr(r[34][i])@r[35][i]
    wanted=tr(a.pre[34])@a.pre[35]
    rec=wrist_rel@expv(rotvec(tr(wrist_rel)@wanted)*lag[:,None])
    active=impact*ease(u,.0,.237)*(1.-smoother(u,1.163,1.521))
    hand=r[35];relative=tr(r[34])@hand
    r[33]=combine_rot(r[33],r0,active)
    r[34]=combine_rot(r[34],r1,active)
    r[35]=r[34]@combine_rot(relative,rec,active)
    next_hand=r[35]@tr(hand)
    for j in range(36,51):r[j]=next_hand@r[j]
    a.contact.point=holding_point(r,a.root,1,a.profile)
    a.contact.axis=mv(r[35],a.profile.axis)
    a.contact.delta=length(a.contact.point-a.path)
    a.emptyPlan=NS(weight=active,pole=pole,angle=bend)
def at_shelf(cfg,debug=False,trained=None):
    p=SideTable(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(p.closed(),trained)
    a.p=replace(p,support=p.support*(1.-.862*ease(p.height,.625,1.082)))
    support_curve(a)
    a.p=p
    unweight(a)
    clearance_pose(a)
    free_hand(a);off_arm(a)
    actual_curve(a)
    if not a.placing:controlled_lift(a)
    near_rim(a);keep_above(a);guard_forearm(a)
    action_hand(a)
    if a.placing:free_pass(a,outward)
    empty_limb(a)
    guard_leg(a)
    attention_pick(a)
    object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid pose')
    return (x,a)if debug else x
