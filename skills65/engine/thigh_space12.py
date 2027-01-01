"""Swept leg clearance for a hand hanging beside a seat.
Rotate the entire relaxed chain around its shoulder, retaining wrist
bend, pronation, hand shape and muscle timing of the original solve."""
from action12 import *
def projected_gap(pts,rad,base,axis):
    d=pts-base
    u=np.clip(dot(d,axis)/np.maximum(.001,dot(axis,axis)),.0,1.)
    return (length(d-u[...,None]*axis)-(.091-.035*u)-rad).min(axis=-1)
def allow_knee(r,root,s,h,engagement,hz):
    j=wrist(s)
    i=leg(s)
    hip=estimate(root,r,i)
    delta=mv(r[i],L[i+1])
    shoulder=estimate(root,r,j-2)
    elbow=shoulder+mv(r[j-2],L[j-1])
    hand=elbow+mv(r[j-1],L[j])
    span=hand-elbow
    targets=[elbow+.52*span,elbow+.811*span,hand]
    for k in (1,4,7,10):
        base=hand+mv(r[j],L[j+k])
        tip=base+mv(r[j+k],L[j+k+1])+mv(r[j+k+1],L[j+k+2])
        targets.extend([base,tip])
    pt=np.stack(targets,axis=1)
    radii=np.array([.032,.028,.022]+[.016,.013]*4)
    right=mv(ry(h),EX)
    shin=unit(cross(EY,delta))
    # Rotate away from the *current* thigh, including the leading knee
    # opening to the side before the weight leaves the seat.
    v=length(flat(delta))
    out=s*unit(combine(right,shin,.772*ease(v,.115,.337)))
    axis=cross(-EY,out)
    ang=np.arange(0.,.913,.048)
    src=pt-shoulder[:,None]
    rads=expv(axis[:,None]*ang[None,:,None])
    trial=mv(rads[:,:,None],src[:,None,:,:])+shoulder[:,None,None]
    gap=projected_gap(trial,radii,hip[:,None,None],delta[:,None,None])
    # A soft lower envelope turns the distance into one smooth gesture.
    # A hand already on the inner side of a knee is not a free pose.
    # Use only the clearance interval connected to the exterior branch.
    gap=np.minimum.accumulate(gap[:,::-1],axis=1)[:,::-1]
    cost=ang[None,:]+np.logaddexp(.0,(.002-gap)/.005)*.116
    w=np.exp(-(cost-cost.min(1,keepdims=True))/.021)
    estimate0=np.sum(w*ang[None],1)/w.sum(1)
    estimate0*=ease(.024-gap[:,0],.0,.037)
    result=envelope(estimate0*engagement,.103*hz,.007)
    result=smooth(result,.065*hz)
    for i in range(1,len(result)):
        result[i]=max(result[i],result[i-1]*np.exp(-1./(.157*hz)))
    result=smooth(result,.048*hz)
    delta0=expv(axis*result[:,None])
    for k in range(j-2,j+16):
        r[k]=delta0@r[k]
    return result
