"""M9.1 | Through-turns use the loaded footprint as their compression
clock. Outside the turning support the travelling gait supplies vertical
motion. Side, speed and root path still come from the original command.
"""
from direction13 import *
from dataclasses import dataclass,replace
@dataclass
class Compression:
    delay:float=.079
    width:float=.154
    shift:float=-.053
    depth:float=.126
    after:float=.042
    carry:float=.738
    yaw_lag:float=.094
    travel:float=.512
    openness:float=.061
def deflect(a,r,feet,c):
    d=a.cut;q=a.request;t=a.t;n=q.hz
    # Locate the central support in the generated feet. The maximum
    # compression is later than the first toe touching the floor.
    anchor=feet[0 if d.land<0 else 1]
    event=min(anchor['anchors13'],key=lambda k:abs(k[3]))
    first,last=event[:2]
    mid=.38*t[first]+.62*t[last]+c.shift
    half=max(.071,.5*(t[last]-t[first]))
    width=c.width+.136*(half-.1)
    time=t-mid
    speed=ease(d.v,1.56,3.92)
    weight=(.606+.455*speed)*(.681+.354*d.steer)*q.drive
    pulse=np.exp(-.5*(time/np.where(time<0,width*.781,width*1.05))**2)
    smooth2=np.exp(-.5*((time-.309)/.106)**2)
    depth=weight*(c.depth*pulse+c.after*smooth2)
    height=a.y_info['desired']
    ripple=height-smooth(height,.142*n)
    base=height+.771*np.clip(.875-smooth(height,.159*n),-.054,.046)
    ideal=base-depth-(1.-c.carry)*ripple
    intended=.841-.037*d.fast+.356*(height-smooth(height,.128*n))-ideal
    initial=d.dip
    d.dip=intended
    suit(a,r,feet)
    d.dip=initial
    a.m09=dict(start=float(t[first]),end=float(t[last]),plant=mid,phase=depth)
def heading_clock(a,c):
    d=a.cut;t=a.t;u=d.u;n=a.request.hz
    pull=c.yaw_lag*np.exp(-.5*((u-.029)/.351)**2)*d.active
    before=d.hip
    d.hip=np.interp(t-pull,t,d.hip)
    d.neck=np.interp(t-.609*pull,t,d.neck)
    d.rib=np.interp(t-.842*pull,t,d.rib)
    d.neck=d.hip+limit(d.neck-d.hip,-.951,.951,.04)
    a.h=d.hip;a.R=ry(a.h);a.heading=a.h;a.heading_slow=a.h
    a.heading_speed=np.gradient(a.h,a.t)
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))
    a.pose_lead=(d.rib-a.h)-.476*d.active*a.y['chest_yaw']
    a.gaze_lead=d.neck-a.h;a.arms_turn=(d.rib-a.h)*.81
    center=np.exp(-.5*(u/.166)**2)
    d.forward*=1.-.334*center
    d.incline*=1.-.261*center

def stepper(a,b,c,*,plant=None):
    q=a.request;d=a.cut;n=q.hz
    r={0:np.broadcast_to(ID,(len(a.t),3,3))}
    rp=ry(a.h+.392*a.y['hip_yaw'])@xyz(d.incline,.0,-.34*d.lateral+.33*a.y['hip_roll'])
    r[1]=blend(straight_hip(a),rp,d.active)
    feet=[foot_plan(a,s)for s in (-1,1)]
    for f in feet:
        support(a,f,b.brake)
        arc_support(a,f)
        if d.outside:relieve(a,f,b)
        else:step_through(a,f,b)
        settle_ankle(a,r[1],f,b)
        relieve_air(a,r[1],f,b)
    line_of_support(a,feet,b)
    for f in feet:
        if f['s']==d.land:continue
        # Keep a following foot trailing during initial compression
        # instead of drawing both heels under the trunk together.
        v=1.-smoother(f['lock'],.01,.93)
        pulse=smooth(v*np.exp(-.5*((d.u+.012)/.157)**2),n*.023)
        local=mv(a.R,V(f['s']*c.openness,a.t*.0,-c.travel*.232))
        f['ank']+=local*pulse[:,None]
    if plant is not None:plant(a,feet,r[1])
    vertical(a,feet,r[1])
    deflect(a,r,feet,c)
    solve_legs(a,feet,r)
    a.feet=feet
    return r


def light_cut(p,debug=False,*,model=None,control=None):
    q=Redirect(**p)if isinstance(p,dict)else p
    if model is None:model=learned()
    c=control or Compression()
    side=foot_choice(q,model)
    b=calibration(q,side)
    b=replace(b,foot_at=b.foot_at-c.delay*1.478)
    a=prep(q,model,b)
    heading_clock(a,c)
    r=stepper(a,b,c)
    knees_before_exit(a,r,b)
    x=finish(a,r)
    return (x,a)if debug else x
