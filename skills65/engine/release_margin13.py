"""Sweep the released arm as one unit when the fingertips approach a high lip."""
from near_reach13 import *
from action12 import envelope
@dataclass
class ShelfReach(SetAside):
    clearance:float=.934
    padding:float=.95
    def closed(self):
        super().closed()
        if not .0<=self.clearance<=1. or not .0<=self.padding<=1.:raise ValueError('Expected fractional edge clearance settings')
        return self
def recover_edge(a):
    q=a.p;h=a.hz
    if not a.placing or q.height<.701 or not q.clearance:return
    u=a.dt/a.back
    rot=ry(-np.clip(a.az,-.944,1.506))
    frame=a.goal-EY*a.offset
    def point(j):return mv(rot,estimate(a.root,a.r,j)-frame)+[.0,.0,inset(a)]
    sh=point(33)
    positions=[]
    for j,z in [(35,.0),(37,.0),(38,.99),(40,.0),(41,1.04),(43,.0),(44,1.11),(46,.0),(47,1.03),(50,1.)]:
        positions.append(point(j)+z*mv(rot@a.r[j],L[j]))
    y=np.stack(positions,axis=1)
    delta=y-sh[:,None]
    # Solve the smallest turn away from the vertical half-plane around
    # the shoulder. Do not twist individual fingers to fix a wrist path.
    base=sh[:,2,None]
    distance=length(flat(delta))
    bearing=np.arctan2(delta[...,0],delta[...,2])
    extent=-.0044-.0072*q.padding
    required=np.arccos(np.clip((extent-base)/np.maximum(.005,distance),-1.,1.))
    yaw_diff=required-bearing
    ramp=ease(bearing,-.206,.148)
    enough=ease(y[...,2],-.021,.007)*ease(.362-abs(y[...,0]),.0,.106)
    band=ease(y[...,1],-.118,-.012)*(1.-ease(y[...,1],.018,.074))
    pulse=smoother(u,.182,.355)*(1.-smoother(u,.725,1.126))
    error=np.max(np.clip(yaw_diff,.0,.288)*enough*ramp*band,axis=1)*pulse
    if error.max()<.006:return
    radius=.14*h*a.back
    lift=envelope(error-.0031,radius,.0041)
    final=smooth(lift,.047*h*a.back)
    turn=q.clearance*final*smoother(u,.107,.302)*(1.-smoother(u,.805,1.184))
    set_world_parent(a.r,33,ry(turn)@a.r[33])
    a.contact.point=holding_point(a.r,a.root,1,a.profile)
    a.contact.axis=mv(a.r[35],a.profile.axis)
    a.contact.delta=length(a.contact.point-a.path)
    a.safeTurn=turn
def settle_grip(cfg,debug=False,trained=None):
    q=ShelfReach(**cfg)if isinstance(cfg,dict)else cfg
    x,a=rest_hand(q,True,trained)
    if a.placing:
        recover_edge(a)
        x=fixq(from_world(a.root,a.r))
        if a.sign<0:x=mirror(x)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid pose')
    return (x,a)if debug else x
