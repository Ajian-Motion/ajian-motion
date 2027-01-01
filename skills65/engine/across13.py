"""Two clearance regimes share a control shape over the height range."""
from watch_step13 import *
@dataclass
class WalkAcross(WatchStep):
    automatic:bool=True
    def check(self):
        super().check()
        if not isinstance(self.automatic,bool):raise ValueError('automatic should be a boolean')
        return self
def adaptive_timing(q):
    h=q.high+q.clearance*.22+max(.0,q.width-.112)*.181
    intensity=ease(h,.074,.204)
    timing=.391+intensity*.408
    return replace(q,timing=timing,schedule=.947-.115*intensity,room_time=.064+.865*intensity)
def walk_across(cfg,debug=False,model=None):
    q=WalkAcross(**cfg)if isinstance(cfg,dict)else cfg
    q.check()
    settings=adaptive_timing(q)if q.automatic else q
    x,a=traverse(settings,True,model)
    a.command=q
    return (x,a)if debug else x
