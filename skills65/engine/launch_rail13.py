"""Plan room to fold the first leg. A shallow forced lift through the
barrier could otherwise reverse the knee at a slow approach."""
from vault12 import *
def distance_to_edge(a,scale=1.):
    if a.idx!=0:return
    q=a.p
    # Reserve room for the rising shin and its leading toes before
    # arriving at the lip. The other leg is still pushing on the ground.
    speed=ease(q.speed,2.35,4.01)
    wall=ease(q.height,.719,1.071)
    near=(.816+.141*wall+.05*speed)*scale
    far=(.516+.076*wall+.075*speed)
    step=near+.5*q.depth
    a.z+=.021*np.logaddexp(.0,(step-a.z)/.021)
    shift=(a.z+.5*q.depth+far-a.travel)
    gain=.018*np.logaddexp(.0,shift/.018)
    a.travel+=gain
    a.l.root[:,2]+=gain
    for f in a.l.feet.values():f['ank'][:,2]+=gain
    a.addedSpace=gain
