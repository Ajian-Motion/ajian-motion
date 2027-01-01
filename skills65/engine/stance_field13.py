"""Allow the supporting leg and pelvis to continue the rotation of a reach.
The paired arms remain under the original inverse-kinematic solver."""
from clock_shelf13 import *
from shelf_weight13 import balance_plan
@dataclass
class SupportedShelf(TimedShelf):
    span:float=.741
    even:float=.125
    meter:float=1.
    borrow:float=.793
    outgoing:float=1.
    release:float=.441
    backstep:float=.718
    weight:float=.736
    bearing:float=.85
    footwork:float=.49
    open_hip:float=.584
    transfer_strength:float=.567
    def closed(self):
        super().closed()
        if any(not .0<=k<=1. for k in (self.bearing,self.footwork,self.open_hip,self.transfer_strength)):
            raise ValueError('Support factors must be between zero and one')
        return self
def torso_response(a,weights):
    p=a.p;b=a.nominal;h=a.hz;dt=a.dt
    high=high_table(a);step=ease(a.step,.0,.17)
    if high<.001 or p.bearing<.001:return
    chest=atan_h(estimate(a.root,a.r,33)-estimate(a.root,a.r,7))
    hips=atan_h(estimate(a.root,a.r,83)-estimate(a.root,a.r,69))
    u=dt/np.where(dt<.0,a.d,a.back)
    active=smoother(u,-1.167,-.516)*(1.-smoother(u,.466,1.279))
    reach=smoother(u,-.905,-.058)*(1.-smoother(u,.099,.916))
    pred=balance_plan(a.transfer.args,u*np.where(dt<.0,.688,.756),weights)
    # Samples with this much lead-in occupy a narrow approach cone.
    # Extrapolate the offset less on wide reaches where the foot turns out.
    face=ease(a.az,.198,1.14)
    reliable=1.-.616*face
    follow=pred[:,0]
    neutral=wrap(hips-chest)
    want=np.clip(follow,-.096,.272)-neutral
    # Separate fore-aft support and facing yaw. Do not rotate either
    # foot on the floor. Each knee has room to follow the pelvis.
    relative=active*high*p.bearing*(reliable+.09*face)
    angle=limit(want,-.388,.268,.081)
    angle=angle*relative
    angle=smooth(angle,h*(.037+.029*face))
    b.waist+=angle
    for index0,f in enumerate(a.feet):
        pole=f['pole']
        f['pole']=pole+angle*(p.footwork*(.693 if not index0 else .84))
    # Changing leg lengths while transferring load can easily cause
    # a false vertical dip. Use the existing solve to cap leg extension.
    forward=a.transfer.args[4]+chest[a.grasp]
    u0=a.grasp
    rot=ry(forward)
    motion=a.root-a.root[u0]
    change=pred[:,:4][:,1:]-pred[u0,1:4]
    old=mv(rot.T,motion)
    delta=change-old
    taper=high*p.transfer_strength*step*reliable*active
    motion=taper[:,None]*mv(rot,np.column_stack([
        limit(delta[:,0],-.05,.035,.014),limit(delta[:,1],-.011,.006,.002),
        limit(delta[:,2],-.024,.013,.012)]))
    lift=high*p.open_hip*step*reliable
    load=lift*(.0148*reach+.0078*active)
    motion+=V(load,-.0053*lift*active,-.137*load)
    b.root+=smooth(motion,.054*h)
    a.linkedHip=NS(heading=angle,root=motion,goal=pred)
    hip_and_chest(a,a.adjustment)
    calibration(a)
def balanced_exchange(cfg,debug=False,trained=None,meter=None,weight=None):
    p=SupportedShelf(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(p.closed(),trained)
    a.p=replace(p,support=p.support*(1.-.862*ease(p.height,.625,1.082)))
    support_curve(a)
    a.p=p
    unweight(a);clearance_pose(a);bias_shoulder(a)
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
    a.clock=scheduled(a,meter)
    x=apply_clock(x,a,a.clock)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid body')
    return (x,a)if debug else x
