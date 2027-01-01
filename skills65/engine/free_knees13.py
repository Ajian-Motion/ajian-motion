"""S8/S9 early steering. Give passing knees width while keeping the
plant and the duration. Reuse the M8 closest-segment measurement."""
from kin12 import *
from swing_guard13 import near_gap
from action12 import envelope
def guard(x,a,limit=.107):
    hz=int(round(1./a.dt))
    local=a.t-a.onset
    # Only inspect the incoming stride. None of the support leg logic
    # inside a vault or the free-flight aperture is changed here.
    gate=smoother(local,-.707,-.559)*(1.-smoother(local,-.224,-.12))
    ids0=np.flatnonzero(gate>0)
    if len(ids0)<3:return x
    small=x[ids0];p,r=fk(small)
    k=np.stack((p[70],p[84]),axis=1)
    b=np.stack((p[71],p[85]),axis=1)
    joints=np.stack((p[69],p[83]),axis=1)
    i,j,delta=near_gap(k,b)
    f0=length(delta)
    demand=limit-.033*.5*(i+j)
    if np.all(f0>=demand):return x
    axis=unit(b-joints)
    # Rotate each plane about its own hip-ankle axis. The differential
    # predicts which of the two legs can contribute with the smaller turn.
    across=unit(p[83]-p[69])
    direction=unit(.413*unit(delta)+.741*across)
    diff=cross(axis,k-joints)*np.stack((i-1.,1.-j),1)[:,:,None]
    weight=dot(diff,direction[:,None])
    gap=np.maximum(.0,demand-f0)*gate[ids0]
    delta_q=(gap/(.004+np.sum(weight*weight,axis=1)))[:,None]*weight
    free=[]
    for m in [0,1]:
        v=delta_q[:,m]
        smooth0=envelope(v,hz*.055,.000451)-envelope(-v,hz*.055,.000451)
        free.append(.169*np.tanh(1.271*smooth0/.169)*gate[ids0])
    for m,key in enumerate([69,83]):
        rot=expv(axis[:,m]*free[m][:,None])
        for index0 in [key,key+1]:r[index0]=rot@r[index0]
    y=x.copy();y[ids0]=from_world(p[1],r)
    a.early_swivel=max(np.max(abs(q))for q in free)
    return fixq(y)
