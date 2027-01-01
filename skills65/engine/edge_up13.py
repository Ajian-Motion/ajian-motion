"""Jogging up onto a ledge. A single raised landing, specified independently
of the preceding ramp, take-off height and trailing foot.
"""
from edge_down13 import *
from stairs12 import envelope as crest
from scipy.interpolate import CubicSpline
@dataclass
class UpStep(Jump):
    action:str='stride'
    speed:float=2.86
    height:float=.267
    drop:float=-.17
    angle:float=0.
    approach:float=0.
    departure:float=0.
    drive:float=-1.
    point:float=.516
    edge_space:float=.035
    def check(self):
        if self.action!='stride' or not -.349<=self.drop<=-.045:raise ValueError('Negative drop gives a rise of 4.5 to 34.9 cm')
        if self.height< -self.drop+.038 or self.height>.419:raise ValueError('Provide at least 3.8 cm extra height')
        if not .2<=self.point<=.786 or not .0<=self.edge_space<=.089:raise ValueError('Check edge placement')
        if abs(self.angle)>39. or abs(self.approach)>48. or abs(self.departure)>49. or max(abs(self.angle+self.approach),abs(self.angle+self.departure))>66.:raise ValueError('Route is close to parallel with ledge')
        if abs(self.heading)>.0001:raise ValueError('Use angle instead of heading when crossing the edge')
        if self.before<1.155 or self.after<1.182:raise ValueError('Provide an approach and exit')
        if self.drive!=-1. and not .0<=self.drive<=1.:raise ValueError('Unknown drive')
        if self.speed>5.501 or self.speed<2.111:raise ValueError('Approach 2.12 to 5.5 m/s')
        if self.exit_speed and (self.exit_speed<2.08 or self.exit_speed>5.52):raise ValueError('Continue at a running speed')
        replace(self,drop=0.).closed()
        return self
def ascender(q):
    p=replace(q)
    side=-1. if q.left else 1.
    end=q.exit_speed or q.speed
    p.exit_speed=q.speed+np.clip(.34*(end-q.speed),-.75,.76)
    turn=np.clip(.716+abs(q.approach)*.004,.64,q.before-.266)
    p.approach_keys=(((-turn-.231,side*q.approach),(-.232,0.)),((-1.13,q.speed),(-.269,q.speed)))
    p.depart_keys=(((.298,.0),(min(q.after-.09,1.169),side*q.departure)),((.117,p.exit_speed),(.926,end)))
    route(p,q)
    return p
def setup_up(q,params=None,adjust=None):
    p=ascender(q) if params is None else params
    a=design(p)
    flight_charge(a,q)
    phase=smoother(a.t,-.695,-.28)*(1.-smoother(a.t,a.d-.208,a.d+.164))
    a.m['head_pitch']+=phase*(.095-.068*abs(q.drop))
    if adjust is not None:adjust(a,q)
    pelvis(a);thorax(a)
    look_through(a,q);fix_eyes(a,q)
    feet=[transfer_leg(a,s)for s in (-1,1)]
    bearing(a,feet)
    h=(-1. if q.left else 1.)*q.angle*RAD
    beam=lambda x:x[...,2]*np.cos(h)-x[...,0]*np.sin(h)
    start=beam(a.origin)+.182
    end=beam(a.target)-.154
    if end<start+.171:raise ValueError('No room to lift both feet')
    edge=mix(start,end,q.point)
    a.lip=edge
    a.wall=h
    a.feet=feet
    return a
def guard_riser(a,q):
    # Estimate clearance on the continuous trajectory, including the
    # leading toe passing the vertical edge between two animation frames.
    hz=q.hz;h=a.wall
    fine=a.t[:,None]+np.linspace(-.5,.5,max(3,int(np.ceil(175./hz))))[None,:]/hz
    for f in a.feet:
        points=f['ank'][:,None]+mv(ry(f['yaw'])[:,None],toe_patches(f['p'],f['toe']))
        actual=CubicSpline(a.t,points,axis=0)(fine)
        d=actual[:,:,:,2]*np.cos(h)-actual[:,:,:,0]*np.sin(h)-a.lip
        probability=np.exp(-1.*(d/.082)**2)
        clear=-q.drop+q.edge_space*probability+np.minimum(0.,d)*2.636
        need0=np.maximum(.0,clear)-actual[:,:,:,1]
        need=crest(need0.max((1,2))+.00031,a.dt,.061)
        f['ank'][:,1]+=need
        f['avoid']=need
        hip=position_of_hip(a.root,a.r,f['s'])
        delta=f['ank']-hip
        s=length(delta)
        air=1.-np.exp(-(np.maximum(.0,f['lift'])/.044)**2)
        debt=.006*np.logaddexp(.0,(s-(LEG-.011))/.006)
        f['distance_payment']=debt*air
        f['ank']-=f['distance_payment'][:,None]*unit(delta)
    a.settle=legs_from_anchors(a.root,a.r,a.feet,hz,.18,.041)
def exit_up(a,q):
    a.stage=None
    x,a=join_runner(a)
    if q.left:x=mirror(x)
    x=orient_world(x,q.angle)
    x[:,2]-=a.lip
    extent=max(2.79,float(np.max(abs(x[:,0]))*2.+.96))
    a.scene=a.stage=ledges([.0],[.0,-q.drop],x[0,2]-1.51,x[-1,2]+1.616,width=extent,name='向上跳入平台')
    a.task=q;a.root=x[:,:3];a.offset=a.lip
    a.events=[['起跳',a.onset],['越过台沿',float(np.interp(.0,x[:,2],a.t))],['落到台面',a.landing],['接跑',a.landing+.663]]
    if not np.isfinite(x).all():raise ValueError('Invalid rise')
    return x,a
def rise_up(cfg,debug=False):
    q=UpStep(**cfg)if isinstance(cfg,dict)else cfg
    a=setup_up(q.check())
    guard_riser(a,q)
    x,a=exit_up(a,q)
    return (x,a)if debug else x
