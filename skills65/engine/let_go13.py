"""Releasing a cup leaves an empty arm. After the fingers open the cup is
no longer an inverse-kinematics target. Carry the elbow plane through its
own arc while the wrist goes back to the moving upper body."""
from follow_pick13 import *
@dataclass
class CarryAndLetGo(SharedLift):
    release:float=1.
    reach_side:float=.713
    openness:float=.663
    sweep:float=.604
    turn_out:float=.689
    def closed(self):
        super().closed()
        if any(not .0<=x<=1. for x in (self.release,self.reach_side,self.openness,self.sweep,self.turn_out)):
            raise ValueError('Expected a release weight in [0,1]')
        return self
def projected(reference,axis):
    return unit(reference-dot(reference,axis)[...,None]*axis)
def phase_wrap(angle0,t,center):
    # Choose one branch from the centre of the return. There is no
    # frame-by-frame choice of side when a projected angle crosses pi.
    anchor=np.argmin(abs(t-center))
    beta=np.unwrap(angle0)
    return beta+(angle0[anchor]-beta[anchor])
def rotate_toward(v,g,axes,lag,u):
    angle=np.arctan2(dot(axes,cross(v,g)),dot(v,g))
    return expv(axes*(phase_wrap(angle,u,.561)*lag)[:,None])
def tangent_roll(ori_end,ori0,local,target,lag,u):
    first=align(mv(ori0,local),target)@ori0
    last=align(mv(ori_end,local),target)@ori_end
    frame=unit(np.cross(unit(local),EY))
    s=mv(first,frame);g=mv(last,frame)
    return rotate_toward(s,g,target,lag,u)@first
def free_pass(a,heading=None):
    p=a.p;r=a.r;t=a.t;hz=a.hz
    h=a.transfer.up;dt=a.dt;i=a.grasp
    gain=p.release*ease(a.y,.664,1.097)
    if gain<=1.e-7:return
    u=dt/a.back
    # Rigid directions at release and rest, relative to the moving shoulder.
    upper0=mv(r[33][i],L[34]);fore0=mv(r[34][i],L[35])
    upper1=mv(a.pre[33],L[34]);fore1=mv(a.pre[34],L[35])
    origin=upper0+fore0;end=upper1+fore1
    n0=unit(origin);n1=unit(end)
    elbow0=angle(upper0,fore0);elbow1=angle(upper1,fore1)
    H=ease(a.y,.791,1.352)
    axis=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
    side=cross(EY,axis)
    # Move the fingers round the outside of the object, curving downward
    # only when they can clear the shelf. Do not keep aiming the palm up.
    onward=smoother(u,.014,.712+.069*H)
    drop=smoother(u,.126+.178*H,1.159+.062*H)
    transfer=onward+(drop-onward)*.387
    curve=origin+(end-origin)*transfer[:,None]
    curve[:,1]=mix(origin[1],end[:,1],drop)
    arc=smoother(u,.021,.397)*(1.-smoother(u,.502,1.061))
    corner=smoother(u,.011,.279)*(1.-smoother(u,.358,.616))
    side_extent=(.026+p.reach_side*.122)*(.88+.21*H)
    curve+=side*(side_extent*arc)[:,None]
    curve+=axis*((-.031+.063*a.sideStep)*arc)[:,None]
    curve[:,1]+=(.008+.016*H)*corner
    # Choose bend separately. The two-bone length remains invariant.
    peak=np.clip(elbow0*.43+(1.357-.237*p.openness)+.071*H,1.031,2.05)
    fore=a.transfer.forecast
    folding=smoother(u,-.089,.443)
    if fore is not None:
        fit=elbow0+np.interp(.339,a.transfer.elapsed,fore[:,5])
        peak+=p.response*np.clip(fit-peak,-.353,.241)*.611
    peak=max(peak,min(elbow0+.039,2.14))
    release_angle=elbow0+(peak-elbow0)*folding
    release_angle=mix(release_angle,elbow1,smoother(u,.283,1.197))
    A=length(upper0);B=length(fore0)
    arm=np.sqrt(np.maximum(.01,A*A+B*B+2.*A*B*np.cos(release_angle)))
    direction=unit(curve)
    if heading is not None:direction=heading(a,u,n0,n1,arm)
    # Transport the elbow around a single continuous shoulder-to-hand
    # axis. At no time is its pole selected from two inverse solutions.
    guide=mv(align(n0,direction),projected(upper0,n0))
    at_rest=mv(align(n1,direction),projected(upper1,n1))
    fold=smoother(u,.072,.947)
    pole=mv(rotate_toward(guide,at_rest,direction,fold,u),guide)
    # Encourage the elbow to release downwards before reaching the ribs.
    thumb_rot=(.144*p.turn_out+.044)*arc
    add=projected(-EY,direction)
    pole=unit(pole+add*thumb_rot[:,None]*np.clip(length(cross(direction,-EY))/.416,.0,1.)[:,None])
    along=((A*A-B*B+arm*arm)/(2.*arm))
    radius=np.sqrt(np.maximum(.0,A*A-along*along))
    upper=direction*along[:,None]+pole*radius[:,None]
    lower=direction*arm[:,None]-upper
    first=tangent_roll(a.pre[33],r[33][i],L[34],unit(upper),smoother(u,.018,1.102),u)
    second=tangent_roll(a.pre[34],r[34][i],L[35],unit(lower),smoother(u,.014,1.156),u)
    initial=tr(r[34][i])@r[35][i]
    finish=tr(a.pre[34])@a.pre[35]
    beta=smoother(u,.017,1.131)
    connect=initial@expv(rotvec(tr(initial)@finish)*beta[:,None])
    # Start blending just as the fingers open. Preserve every digit's
    # animation relative to the rotating hand.
    mix0=gain*smoother(u,.026,.264)*(1.-smoother(u,1.231,1.569))
    old_hand=r[35]
    old_local=tr(r[34])@old_hand
    r[33]=combine_rot(r[33],first,mix0)
    r[34]=combine_rot(r[34],second,mix0)
    r[35]=r[34]@combine_rot(old_local,connect,mix0)
    diff=r[35]@tr(old_hand)
    for j in range(36,51):r[j]=diff@r[j]
    a.contact.point=holding_point(r,a.root,1,a.profile)
    a.contact.axis=mv(r[35],a.profile.axis)
    a.contact.delta=length(a.contact.point-a.path)
    a.releasePlan=NS(n=direction,pole=pole,weight=mix0,flex=release_angle)
def near_rim(a):
    # The hand has a finite width. Reserve room for the fingers as well
    # as the held item, but leave the approach to the contact itself intact.
    if not a.p.daylight:return
    old=a.path.copy()
    shelf_room(a)
    if a.placing:
        noncontact=smoother(a.dt,.0,.258*a.back)
        a.path=mix(a.path,old,noncontact[:,None])
def transfer_object(cfg,debug=False,trained=None):
    p=CarryAndLetGo(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(p.closed(),trained)
    support_curve(a)
    free_hand(a);off_arm(a)
    actual_curve(a)
    if not a.placing:controlled_lift(a)
    near_rim(a)
    action_hand(a)
    if a.placing:free_pass(a)
    guard_leg(a);attention_pick(a);object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid pose')
    return (x,a)if debug else x
