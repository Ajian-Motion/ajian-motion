"""S9. Unsupported clearance with explicit approach, launch and turn.
The approach may be lengthened by the task author. No live player input.
"""
from arc_exit13 import *
from flight_drive13 import flight_charge
@dataclass
class Leap(Over):
    drive:float=-1.
    build_speed:bool=False
    def check(self):
        super().check()
        if self.drive!=-1. and not .0<=self.drive<=1.:raise ValueError('Drive is -1 or between 0 and 1')
        if not isinstance(self.build_speed,bool):raise ValueError('build_speed must be boolean')
        return self

def accelerate(q):
    """Retain the initial and exit speeds. Search only within the time
    and speed budget for a supported launch. Do not shorten the gap."""
    try:return preflight(q)
    except ValueError as err:
        if 'gap too wide' not in str(err) or not q.build_speed:raise
    speed=q.speed
    reach=min(5.54,q.speed+min(2.28,1.992*(q.before-.39)))
    for v in np.linspace(q.speed,reach,14)[1:]:
        try:
            p,light=preflight(replace(q,speed=v,exit_speed=q.exit_speed or q.speed))
        except ValueError as err:
            if 'gap too wide'not in str(err):raise
            continue
        dt=round(q.hz*(np.sqrt(19.62*p.height)+np.sqrt(19.62*(p.height+q.drop+.039)))/9.81)/q.hz
        motion=p.stride/dt
        if motion>5.626 or p.speed>reach+.126 or motion>reach+.592:continue
        first=-min(2.092,q.before-.044)
        p.approach_keys=(p.approach_keys[0],((first,speed),(first*.574,.482*speed+.518*p.speed),(-.168,p.speed)))
        return p,light
    raise ValueError('gap too wide for this speed, angle and available run-up')
def free_core(q):
    p,light=accelerate(q)
    p.closed()
    route(p,q)
    a=design(p)
    a.light=light
    flight_charge(a,q)
    bound_motion(a,q,light)
    pelvis(a)
    thorax(a)
    look_through(a,q)
    fix_eyes(a,q)
    feet=[transfer_leg(a,s)for s in(-1,1)]
    bearing(a,feet)
    h=(-1. if q.left else 1.)*q.angle*RAD
    beam=lambda x:x[...,2]*np.cos(h)-x[...,0]*np.sin(h)
    if q.kind=='gap':
        full=beam(a.target-a.origin)
        pad=np.clip((full-q.width-.26)*.48,.045,.559)
        z0=beam(a.origin)+.184+pad
    else:
        z0=fit_lip(a,q,feet,h)
        fence(a,q,feet,z0,h)
    protect(a,feet)
    x,a=join_runner(a)
    x=rebase(x,a,q,z0)
    if not np.isfinite(x).all():raise ValueError('invalid jump trajectory')
    return x,a
def fly_through(config,debug=False):
    q=Leap(**config)if isinstance(config,dict)else config
    q.check()
    x,a=free_core(q)
    if q.run_up:
        velocity=q.speed*np.cos((q.approach+q.angle)*RAD)
        if velocity<.79:raise ValueError('approach close to parallel with edge')
        best=abs(q.run_up+x[0,2])
        for _ in range(4):
            error=q.run_up+x[0,2]
            before=np.clip(a.onset+error/velocity,1.18,18.94)
            if best<.56*velocity/q.hz+.006 or abs(before-a.onset)<.46/q.hz:break
            y,b=free_core(replace(q,before=before))
            check=abs(y[0,2]+q.run_up)
            if check>=best:break
            best=check;x,a=y,b
        if best>.79*q.speed/q.hz+.035:raise ValueError('cannot meet run-up distance')
        if q.kind=='gap':
            residual=x[0,2]+q.run_up
            x[:,2]-=residual
            a.offset+=residual
            a.scene=a.stage=full_stage(q,x)
    a.run_up=-x[0,2]
    return (x,a)if debug else x
