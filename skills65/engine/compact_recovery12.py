"""Restrict the landing correction to an extra close-set recovery.
The weight-bearing ankle stays put. Only the other foot receives clearance."""
from through_stairs12 import *
from kin12 import smoother
@dataclass
class CompactRecovery(ThroughReturn):
    small_steps:int=3
    release_gain:float=1.
    def closed(self):
        super().closed()
        if not 0.<=self.release_gain<=1.:raise ValueError('Expected release_gain in [0,1]')
        return self
def transfer(a,q):
    if q.small_steps<3 or a.p.rise>=0.:return
    b=a.passClock-a.schedule['n']
    weight=q.release_gain*q.drive_out
    # The next short foot exchange takes place before full stride resumes.
    # Delay the return to a flat-running hip lead until that leg has cleared.
    guide=smoother(b,.54,1.575)*(1.-smoother(b,1.575,2.67))
    correction=-.027*guide*weight
    a.root[:,2]+=correction
    a.depth+=correction
    pre=np.exp(-((b-1.51)/.871)**2)*weight
    a.extra_lean+=.022*pre
    a.add_hip_pitch+=.014*pre
    a.eyes-=.007*pre
def float_to_step(a,side,v,ankle,toe):
    q=a.request
    if q.small_steps<3:return v
    g=a.schedule;mid,u=indices(a,side)
    # Which ankle is crossing and which is bearing weight follow from the
    # clock and foot parity, including the opposite turn and variable fps.
    last=(g['k'][mid]==g['n']+q.small_steps-1)
    free=last*smoother(u,-.28,.171)*(1.-smoother(u,.24,.745))
    yfloor=rocker(ankle,toe)[0]+g['y'][-1]
    lift=np.clip(v[:,1]-yfloor,.0,.12)
    active=q.drive_out*q.release_gain
    missing=.003*np.logaddexp(.0,(.034-lift)/.003)
    raise_by=smooth(missing*free,.021*a.p.hz)*active
    v[:,1]+=raise_by
    return v
def recover(spec,debug=False):
    if isinstance(spec,dict):spec=CompactRecovery(**spec)
    return return_run(spec,debug)

