"""Reserve a safe stance before projecting the foot over a higher beam."""
from across13 import *
@dataclass
class OverBeam(WalkAcross):
    guard_margin:float=1.
    margin:float=1.
    longer:float=.0
    widen:float=.857
    cartesian:float=.0
    reserve_time:float=.0
    release_early:float=.0
    def check(self):
        super().check()
        if any(not .0<=z<=1. for z in (self.guard_margin,self.margin,self.longer,self.widen,self.cartesian,self.reserve_time,self.release_early)):raise ValueError('Clearance options must be fractions')
        return self
def planning(q):
    p=adaptive_timing(q)if q.automatic else q
    x=a=None
    for it in range(3):
        try:x,a=body_plan(p)
        except ValueError as ex:
            if 'room between'not in str(ex)or not p.widen or p.longer>=1.:raise
            p=replace(p,longer=min(1.,p.longer+.673));continue
        if not p.widen or it==2 or p.longer>.984:break
        room=a.ground.fromEdge+a.ground.toEdge
        allowance=.149+.632*(q.high+q.clearance)+.115*q.width
        if room>=allowance-.001:break
        # The root remains on its requested clock. Make the gait cover a
        # little more ground before its next transfer of support.
        amount=(allowance-room)/max(.253,room+q.width+.205)
        adapt=np.clip(p.longer+p.widen*(amount*3.98+.067),.0,1.)
        p=replace(p,longer=adapt)
    if a is None:raise ValueError('No available steps to cross this beam')
    # Use only the interval in which the other foot has already taken
    # weight. Earlier release is allowed when the trailing toe starts
    # unusually close to the beam on a slow diagonal stride.
    if p.release_early:
        first,rear=a.steps
        gate=1.-ease(a.ground.fromEdge,.085,.182)
        available=max(0,rear[1]-first[2]-max(1,round(.024*p.hz)))
        if available:
            added=min(available,round(.093*p.hz*gate*p.release_early))
            a.steps=[first,(rear[0],rear[1]-added,rear[2])]
            a.advance=added
    return x,a
def cross_beam(cfg,debug=False,model=None):
    q=OverBeam(**cfg)if isinstance(cfg,dict)else cfg
    x,a=planning(q.check())
    y=reshape(x,a,model)
    y=centered(y,a)
    y=shift_trunk(y,a)
    y=finish_step(y,a)
    a.command=q
    return (y,a)if debug else y
