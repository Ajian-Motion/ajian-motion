"""Whole body clearance when the shelf is close to the actor.
Adjust available room before lifting and during recovery instead of
forcing the elbow to fold around the near edge."""
from shelf_arc13 import *
@dataclass
class SetAside(ShelfCarry):
    release:float=.611
    recovery:float=.967
    support:float=.941
    response:float=.812
    swing:float=.405
    drop:float=.241
    turn_out:float=.576
    daylight:float=.613
    settle:float=.917
    shoulder:float=.782
    margin:float=.375
    def closed(self):
        super().closed()
        if min(self.settle,self.shoulder,self.margin)<.0 or max(self.settle,self.shoulder,self.margin)>1.:
            raise ValueError('Expected fractions for trunk and clearance')
        return self
def calibration(a):
    a.guide=elbow_guide(a,a.t)
    i=a.grasp
    sh=estimate(a.root,a.r,33)[i:i+1]
    a.target=prepare_hold(a,sh,a.goal,a.guide[i:i+1],*neutral_contact(a))
def clearance_pose(a):
    p=a.p;t=a.t;b=a.transfer
    gain=p.settle*ease(p.height,.764,1.127)
    if gain<1e-6:return
    normal=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
    shoulder=estimate(a.root,a.r,33)
    gap=dot(a.goal-shoulder,normal)-inset(a)
    # Keep the centre of the elbow in the near half-space while the
    # hand is loaded. After the cup is clear, the wrist can travel freely.
    cushion=.272+.029*b.up+.016*a.lat
    crowd=np.clip((cushion-gap),.0,.152)
    arrival=-a.dt/a.d
    leave=a.dt/a.back
    start=smoother(arrival,.0,.509)*(1.-smoother(arrival,.685,1.212))
    finish=smoother(leave,.0,.437)*(1.-smoother(leave,.605,1.166))
    near=smoother(arrival,-.664,-.073)*(1.-smoother(arrival,.183,.874))
    # Do not lengthen an already straight arm at the object.
    shoulder_angle=b.args[5]
    enough=ease(shoulder_angle,.358,.949)
    reserve=near*enough*.632
    out=np.maximum((.951 if a.placing else .812)*start,(.55 if a.placing else .97)*finish)
    minspace=.011+.046*enough
    move=out*crowd+(1.-out)*np.minimum(minspace,crowd)*reserve
    move=gain*smooth(move,.073*a.hz)
    if move.max()<.001:return
    a.adjustment['root']-=normal[None,:]*(move*.607)[:,None]
    a.adjustment['spin']+=move*.78
    a.adjustment['pitch']-=move*.377
    a.adjustment['tilt']-=move*.243*a.lat
    a.adjustment['shoulders']+=move*.141
    a.nominal.waist+=move*.468
    hip_and_chest(a,a.adjustment)
    calibration(a)
    a.room=move
def keep_above(a):
    p=a.p;b=a.transfer
    active=ease(p.height,.831,1.164)
    if active<1e-5:return
    # A high vessel leaves less vertical room than a low cup. Vary the
    # elbow's outside bias early in the reach, independently of wrist bend.
    room=getattr(a,'room',a.zero)
    t=a.dt/a.back if not a.placing else -a.dt/a.d
    front=smoother(t,-.274,-.061)*(1.-smoother(t,.366,.741))
    gain=active*(.38+.62*ease(p.height,.919,1.238))
    amount=p.shoulder*gain*(.156+.422*ease(room,.014,.079))
    normal=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
    side=cross(EY,normal)
    offset=(amount*front)[:,None]*(.713*side+.39*EY-.272*normal)
    a.guide=unit(a.guide+offset)
    # Clearance at the edge during the loaded portion is independent of
    # how quickly the empty hand lowers on departure.
    step=smoother(t,.069,.316)*(1.-smoother(t,.748,1.078))
    lift=p.margin*.022*step*active
    a.path+=lift[:,None]*(EY-.19*normal)
def rest_hand(cfg,debug=False,trained=None):
    q=SetAside(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(q.closed(),trained)
    a.p=replace(q,support=q.support*(1.-.862*ease(q.height,.625,1.082)))
    support_curve(a)
    a.p=q
    clearance_pose(a)
    free_hand(a);off_arm(a)
    actual_curve(a)
    if not a.placing:controlled_lift(a)
    near_rim(a)
    keep_above(a)
    action_hand(a)
    if a.placing:free_pass(a,outward)
    guard_leg(a);attention_pick(a);object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid pose')
    return (x,a)if debug else x
