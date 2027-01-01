"""Keep each free wrist on the character's side of an elevated shelf."""
from stand_aside13 import *
@dataclass
class SwingShelf(SideTable):
    backstep:float=.773
    push:float=.639
    timing:float=.682
    def closed(self):
        super().closed()
        if any(not .0<=k<=1. for k in (self.backstep,self.push,self.timing)):
            raise ValueError('Arm timing and weight transfer use [0,1]')
        return self
def bias_shoulder(a):
    p=a.p
    w=high_table(a)*p.backstep
    if w<.001:return
    normal=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
    gap=dot(a.goal-estimate(a.root,a.r,33),normal)-inset(a)
    u=a.dt/(a.back if a.placing else -a.d)
    height=ease(p.height,.911,1.268)
    limit=.307+.043*height
    use=smoother(u,.0,.421)*(1.-smoother(u,.529,.938))
    gap_needed=smooth(np.clip(limit-gap,.0,.14),a.hz*.053)
    move=gap_needed*w*use
    if move.max()<.0001:return
    a.adjustment['root']-=move[:,None]*(.744*normal+.039*EY)
    a.adjustment['tilt']-=move*.46*a.lat
    a.adjustment['pitch']-=move*.517
    a.nominal.waist+=move*.222
    hip_and_chest(a,a.adjustment)
    calibration(a)
    a.roomShift=move
def cross_elbow(a,u,n0,n1,b0,end,side,H):
    p=a.p
    y0=float(yaw(n0));y1=phase_wrap(yaw(n1),u,1.045)
    phi0=np.arcsin(np.clip(n0[1],-1.,1.))
    phi1=np.arcsin(np.clip(n1[:,1],-1.,1.))
    high=ease(a.y,1.183,1.455)
    # The wrist starts outside the cup rim. Maintain a slight elbow bend
    # until the hand comes clear. The resting forearm may rotate afterward.
    bias=p.elbow
    y=high_table(a)
    degree=.381+.475*b0+.162*side+.343*bias+(.442 if a.placing else .394)
    peak=np.clip(degree,1.621+.084*bias,2.093)+.038*side
    # Travel is estimated as a broad phase curve in the body's frame.
    # The geometric impulse is bounded; very high elbow flexion would
    # pull the palm back towards the head.
    if a.transfer.forecast is not None and a.placing:
        target=np.interp(.297,a.transfer.elapsed,a.transfer.forecast[:,5])
        peak+=p.response*.356*np.clip(target+b0-peak,-.243,.182)
    peak=max(peak,b0+.034)
    t0=.33+.103*p.timing+.043*side
    target=mix(b0,peak,mix(ease(u,-.016,t0),smoother(u,-.064,t0+.033),.529))
    fold=mix(ease(u,.456,1.231),smoother(u,.334,1.272),p.rest)
    angle0=mix(target,end,fold)
    k0=.226+.041*H
    progress=mix(ease(u,k0,1.187),smoother(u,.096,1.26),.64)
    if not a.placing:
        progress=mix(ease(u,.26,1.108),smoother(u,.071,1.177),.59)
    dw=high*.049+.097+.052*p.reach_side
    up=smoother(u,-.026,.239)*(1.-smoother(u,.24,.518))
    phi=mix(phi0,phi1,progress)+dw*up
    side_peak=a.az+.577+.268*p.push-.261*side
    # Keep a side reach close to the frontal plane. A small opening of
    # the fingers occurs while the wrist is still pointing towards the cup.
    intermediate=np.clip(side_peak,.02,1.599+.072*p.inward)
    early=.238+.124*side
    toward=mix(smoother(u,-.044,.453),ease(u,.016,.421),.717)
    yaw_mid=mix(y0,intermediate,toward)
    yaw_out=mix(yaw_mid,y1,smoother(u,.493+.049*H,1.132))
    return angle0,V(np.sin(yaw_out)*np.cos(phi),np.sin(phi),np.cos(yaw_out)*np.cos(phi))
def transition(a):
    p=a.p
    unweight(a);clearance_pose(a);bias_shoulder(a)
    free_hand(a);off_arm(a)
    actual_curve(a)
    if not a.placing:controlled_lift(a)
    near_rim(a);keep_above(a);guard_forearm(a)
    action_hand(a)
    if a.placing:free_pass(a,outward)
    empty_limb(a,cross_elbow)
def cupboard(cfg,debug=False,trained=None):
    p=SwingShelf(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(p.closed(),trained)
    a.p=replace(p,support=p.support*(1.-.862*ease(p.height,.625,1.082)))
    support_curve(a)
    a.p=p
    transition(a)
    guard_leg(a);attention_pick(a);object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    if not np.isfinite(x).all():raise ArithmeticError('Nonfinite release')
    return (x,a)if debug else x
