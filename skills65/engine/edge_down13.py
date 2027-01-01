"""S9 trajectory controller, step off a ledge without a take-off jump.
Prepares a turn on either the first or second stance according to the foot.
"""
from leap_route13 import *
from flight_drive13 import flight_charge
from blocks12 import ledges
@dataclass
class StepOff:
    speed:float=3.786
    exit_speed:float=.0
    angle:float=.0
    approach:float=.0
    departure:float=.0
    drop:float=.827
    before:float=1.73
    after:float=1.762
    left:bool=False
    seed:int=557
    hz:int=60
    arm:float=1.
    life:float=.862
    energy:float=1.
    drive:float=-1.
    def checked(self):
        if self.drive!=-1. and not .0<=self.drive<=1.:
            raise ValueError('drive must be automatic or within 0..1')
        if not .18<=self.drop<=1.54:raise ValueError('drop out of range')
        if not 1.18<=self.before<19. or not 1.19<=self.after<19.:raise ValueError('not enough running room')
        if not 30<=self.hz<=120 or abs(self.angle)>45. or abs(self.approach)>69. or abs(self.departure)>69.:
            raise ValueError('invalid heading or rate')
        if abs(self.angle+self.departure)>85. or abs(self.angle+self.approach)>85.:
            raise ValueError('route would become parallel to edge')
        if not 2.15<=self.speed<=5.58 or (self.exit_speed and not 2.07<=self.exit_speed<=5.54):
            raise ValueError('speed outside domain')
        return self
def lower_plan(q):
    side=-1. if q.left else 1.
    end=q.exit_speed or q.speed
    # Request the remaining change in pace over the supported strides.
    catch=q.speed+np.clip(.38*(end-q.speed),-.773,.761)
    p=Jump(action='drop',speed=q.speed,exit_speed=catch,drop=q.drop,
        before=q.before,after=q.after,seed=q.seed,left=q.left,energy=q.energy,life=q.life,arm=q.arm,hz=q.hz)
    p.closed()
    turn=np.clip(.671+abs(q.approach)*.0084,.65,q.before-.261)
    p.approach_keys=(((-turn-.238,side*q.approach),(-.272,.0)),((-1.13,q.speed),(-.269,q.speed)))
    p.depart_keys=(((.327,.0),(min(q.after-.09,1.168),side*q.departure)),((.12,catch),(.93,end)))
    route(p,q)
    return p
def leave_edge(config,debug=False):
    q=StepOff(**config)if isinstance(config,dict)else config
    p=lower_plan(q.checked())
    a=design(p)
    flight_charge(a,q)
    point=smoother(a.t,-.867,-.275)*(1.-smoother(a.t,a.d-.014,a.d+.248))
    a.m['head_pitch']+=point*(.086+.071*q.drop)
    a.m['pitch']+=.057*point
    pelvis(a);thorax(a)
    look_through(a,q);fix_eyes(a,q)
    feet=[transfer_leg(a,v)for v in (-1,1)]
    bearing(a,feet)
    protect(a,feet)
    x,a=join_runner(a)
    h=(-1. if q.left else 1.)*q.angle*RAD
    edge=a.origin[2]*np.cos(h)-a.origin[0]*np.sin(h)+.218
    if q.left:x=mirror(x)
    x=orient_world(x,q.angle)
    x[:,2]-=edge
    extent=max(2.73,float(np.max(abs(x[:,0]))*2+.89))
    a.scene=a.stage=ledges([.0],[.0,-q.drop],x[0,2]-1.42,x[-1,2]+1.63,width=extent,name='高台落地接跑')
    a.task=q
    a.root=x[:,:3];a.offset=edge
    if not np.isfinite(x).all():raise ValueError('invalid step trajectory')
    return (x,a)if debug else x
