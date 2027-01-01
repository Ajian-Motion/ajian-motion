"""Use the shelf's actual angle to curve the empty hand out from under a lip."""
from let_go13 import *
@dataclass
class ShelfCarry(CarryAndLetGo):
    swing:float=.751
    drop:float=.608
    unwind:float=.653
    def closed(self):
        super().closed()
        if min(self.swing,self.drop,self.unwind)<.0 or max(self.swing,self.drop,self.unwind)>1.:
            raise ValueError('Expected swing, drop and unwind as fractions')
        return self
def outward(a,u,n0,n1,arm):
    # The motion of a short arm passing near the shoulder is better
    # represented on the sphere than by normalising a short chord.
    p=a.p
    xaxis=ry(np.clip(a.az,-.944,1.506))
    local=tr(xaxis)
    phi0=np.arcsin(np.clip(n0[1],-1.,1.))
    phi1=np.arcsin(np.clip(n1[:,1],-1.,1.))
    yaw0=yaw(mv(local,n0))
    yaw1=phase_wrap(yaw(mv(local,n1)),u,1.1)
    high=a.transfer.up;upper=ease(a.y,1.052,1.37)
    # Release opposite the near edge first. The elbow remains slightly
    # folded until the hand has left the shelf in the horizontal plane.
    lower=mix(ease(u,.147+.151*high,1.179),smoother(u,.02+.232*high,1.124),p.drop)
    top=1.-smoother(u,.27,.561)
    moment=ease(u,.0,.211)*top
    phi=mix(phi0,phi1,lower)
    phi+=moment*(.096+.05*p.reach_side)*(.62+.38*upper)
    phi+=.087*high*smoother(u,.0,.328)*(1.-smoother(u,.318,.841))
    withdrawal=mv(local,estimate(a.root,a.r,33)-a.goal)[:,2]+inset(a)
    target=-.064-p.swing*.072
    arm_z=arm*np.maximum(.18,np.cos(phi))
    ratio=(target-withdrawal)/arm_z
    angle_near=np.arccos(np.clip(ratio,-.181,.964))
    crossing=(u>.384)&(u<=.729)
    peak=np.clip(np.quantile(angle_near[crossing],.736),.412,1.412)
    peak+=.068*(p.reach_side-.5)
    pitch=ease(phi0,-.586,.581)
    near=smoother(u,-.058,.431+.078*pitch)
    near=mix(near,ease(u,.022,.427+.123*pitch),.476)
    last=smoother(u,.546+.141*high,1.139)
    middle=mix(yaw0,peak,near)
    # Split the withdrawal and release of the upper arm roll. At the end
    # the hand points naturally down and moves with quiet stance again.
    alpha=mix(middle,yaw1,last)
    alpha+=p.unwind*.052*smoother(u,.204,.612)*(1.-smoother(u,.62,1.097))
    return mv(xaxis,V(np.sin(alpha)*np.cos(phi),np.sin(phi),np.cos(alpha)*np.cos(phi)))
def carry_route(cfg,debug=False,trained=None):
    p=ShelfCarry(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(p.closed(),trained)
    support_curve(a)
    free_hand(a);off_arm(a)
    actual_curve(a)
    if not a.placing:controlled_lift(a)
    near_rim(a)
    action_hand(a)
    if a.placing:free_pass(a,outward)
    guard_leg(a);attention_pick(a);object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid pose')
    return (x,a)if debug else x
