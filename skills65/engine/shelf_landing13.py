"""Separate weight transfer from wrist clearance during a high shelf exchange."""
from stance_field13 import *
@dataclass
class ShelfLanding(SupportedShelf):
    bearing:float=.961
    footwork:float=.626
    open_hip:float=.742
    transfer_strength:float=.83
    touch:float=.683
    redirect:float=.706
    lean:float=.789
    spare:float=.728
    def closed(self):
        super().closed()
        if any(not .0<=k<=1. for k in (self.touch,self.redirect,self.lean,self.spare)):
            raise ValueError('Use values between zero and one')
        return self
def reallocate(a):
    if not hasattr(a,'roomShift'):return
    p=a.p
    # For an empty descending hand there is a choice between a big
    # backward sway of the entire pelvis and a small rotation of the ribs.
    # Allocate a part of the former to the latter.
    normal=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
    w=ease(a.az,.334,.947)*high_table(a)
    crouch=ease(a.transfer.args[5],.92,1.58)
    use=w*(.228+.772*crouch)
    if use<=.0001:return
    length0=getattr(a,'room',.0)*.607+a.roomShift*.744
    # Keep an allowance for the shelf, then soften the peak. No
    # forward push is applied at the instant the object touches down.
    g=smoother(abs(a.dt)/np.where(a.dt<.0,a.d,a.back),.026,.301)
    free=np.maximum(.0,length0-(.055-.026*p.spare))
    refund=smooth(g*use*free*p.redirect,.052*a.hz)
    a.adjustment['root']+=refund[:,None]*normal
    # Move away at chest height without leaning with the whole lower body.
    turn=a.nominal.h+a.nominal.spin
    head=mv(ry(-turn),normal)
    a.adjustment['pitch']-=refund*p.lean*head[:,2]*1.438
    a.adjustment['tilt']-=refund*p.lean*head[:,0]*1.369
    a.share=refund
    hip_and_chest(a,a.adjustment)
    calibration(a)
def gentle_stop(a,tau):
    p=a.p
    if a.stow or high_table(a)<1.e-4 or not p.touch:return tau
    # No held frames. Leave a little more of the available time to
    # the reversal when the hand is moving quickly on either side.
    width=np.clip(.15*min(a.d,a.back),.068,.116)
    activity=.31 if a.placing else .582
    w=high_table(a)*activity*p.touch
    use=a.dt/width
    spread=w*np.exp(-.5*use*use)*(1.-smoother(abs(use),2.5,3.84))
    timing=a.t-a.dt*spread
    clock=PchipInterpolator(a.t,tau)(timing)
    clock[0]=a.t[0];clock[-1]=a.t[-1];clock[a.grasp]=a.c
    if np.any(np.diff(clock)<.249/a.hz):raise ArithmeticError('Reached too rapidly')
    return clock
def pickup(cfg,debug=False,trained=None,meter=None,weight=None):
    p=ShelfLanding(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(p.closed(),trained)
    a.p=replace(p,support=p.support*(1.-.862*ease(p.height,.625,1.082)))
    support_curve(a)
    a.p=p
    unweight(a);clearance_pose(a);bias_shoulder(a)
    reallocate(a)
    torso_response(a,weight)
    free_hand(a);off_arm(a);actual_curve(a)
    if not a.placing:controlled_lift(a)
    near_rim(a);keep_above(a);guard_forearm(a)
    action_hand(a)
    if a.placing:free_pass(a,outward)
    empty_limb(a,cross_elbow)
    guard_leg(a);attention_pick(a);object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    a.clock=gentle_stop(a,scheduled(a,meter))
    x=apply_clock(x,a,a.clock)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid exchange')
    return (x,a)if debug else x
