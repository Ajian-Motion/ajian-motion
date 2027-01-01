"""Single hand exchange for vertical vessels. Preserve low-level grasp
calibration. Predict shoulder and wrist travel from today's contact pose."""
from release_margin13 import *
@dataclass
class TableReach(ShelfReach):
    daylight:float=.451
    margin:float=.73
    settle:float=1.
    shoulder:float=.768
    above:float=.924
    def closed(self):
        super().closed()
        if not .0<=self.above<=1.:raise ValueError('above must be in [0,1]')
        if self.item not in ('cup','bottle')or self.grip=='over':raise ValueError('Use a vessel with side grasp')
        return self
def guard_forearm(a):
    q=a.p
    if q.height<.851 or not q.above:return
    i=a.grasp
    shoulder=estimate(a.root,a.r,33)[i]
    elbow=shoulder+a.target.high[0]*length(L[34])
    hand=a.target.dest[0]
    origin=a.goal-a.offset*EY
    ends=mv(ry(-np.clip(a.az,-.944,1.506)),np.stack([elbow,hand])-origin)
    n=ends[:,2]+inset(a)
    span=n[1]-n[0]
    # At the predicted handover, can a tapered forearm reach over the lip?
    if span<.017 or n[1]<-.027:return
    t=np.clip(-n[0]/span,.0,1.)
    clearance=mix(ends[0,1],ends[1,1],t)-.043+.017*t
    gate=q.above*ease(q.height,.851,1.166)
    level=gate*np.clip((.004-clearance)/.043,.0,.865)
    if level<=.006:return
    pulse=smoother(a.dt,-.814*a.d,-.186*a.d)*(1.-smoother(a.dt,.106*a.back,.617*a.back))
    a.guide=unit(a.guide+(level*pulse)[:,None]*EY)
    a.target=prepare_hold(a,shoulder[None,:],a.goal,a.guide[i:i+1],*neutral_contact(a))
    a.armRoom=level
def exchange(cfg,debug=False,trained=None):
    q=TableReach(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(q.closed(),trained)
    a.p=replace(q,support=q.support*(1.-.862*ease(q.height,.625,1.082)))
    support_curve(a)
    a.p=q
    clearance_pose(a)
    free_hand(a);off_arm(a)
    actual_curve(a)
    if not a.placing:controlled_lift(a)
    near_rim(a);keep_above(a);guard_forearm(a)
    action_hand(a)
    if a.placing:
        free_pass(a,outward)
        recover_edge(a)
    guard_leg(a)
    attention_pick(a)
    object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid shelf motion')
    return (x,a)if debug else x
