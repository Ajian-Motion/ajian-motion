"""Roll the stride change through the hip and knee, use shin damping
before finishing motion at the sliding contact patch.
"""
from stride_reach13 import *

def adapt(plan,mode='loaded',relax=.028,rhythm=.764,shape=.47,limit=.182):
    raw,layout=synthesize(plan)
    y,a=regulate(raw,layout,limit,shape,mode)
    if relax>0.:
        for i,w in enumerate(a.windows):
            A,B=a.routes[i:i+2];h=a.hz
            on=A.start/h+A.actor.end
            off=B.start/h+B.actor.begin
            # Never smooth the launch itself. Angular corrections are
            # applied over the flight-to-flight interval only.
            left=int(np.ceil(on*h))+1
            right=int(np.floor(off*h))
            seg=slice(left,right)
            prior=raw[seg].copy()
            prior[:,[0,2]]=y[seg][:,[0,2]]
            y[seg]=trim_change(prior,y[seg],a.hz,relax,.26)
    return retime(y,a,rhythm)
def guide(plan,mode='loaded',relax=.028,rhythm=.764,shape=.47,limit=.182,
          sigma=.024,weight=.976,settings=None):
    x,a=adapt(plan,mode,relax,rhythm,shape,limit)
    return flex(x,a,sigma,weight,settings)
