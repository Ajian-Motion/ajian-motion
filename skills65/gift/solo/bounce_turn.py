"""Plan the side of a rebound in a tight turn.
At a fixed release, floor and catch time, a change to the 2-D impact point
gives linear offsets before and after impact. Neither the vertical flight
nor the running motion needs to be retimed.
"""
import numpy as np

def horizontal_turn(d,q,e,k,t,axis,seed,bound):
    if seed<.195:return axis*seed
    n=41
    angle=np.linspace(-1.25,1.25,n)
    tangent=d.basis[e.floor,:,2]
    directions=np.cos(angle)[:,None]*axis+np.sin(angle)[:,None]*tangent
    # Evaluate the body where each candidate crosses a leg. The body may
    # already be turning away from its orientation at the impact frame.
    lo=d.actor
    links=[(lo.at(j)[k],lo.at(j+1)[k],d.request.radius+r+.004)
          for p in (69,83)for j,r in zip(range(p,p+3),(.076,.049,.067))]
    side=d.basis[k,:,0]*d.request.hand
    off=q[k]-lo.root[k]
    safe=(np.sum(off*side,axis=1)-.103)
    facing=directions@side.T
    # Direction-preserving corrections should not cut across the runner's midline.
    a_min=np.max(-safe[None,:]/np.maximum(facing*t[None,:],.126),axis=-1)
    required=np.maximum(.0,a_min)
    for start,end,rad in links:
        seg=end-start
        rel=q[k]-start
        ss=np.sum(seg*seg,axis=1).clip(1.e-8)
        # Balls occupy the shaft of a capsule or an endpoint cap.
        ps=np.sum(rel*seg,axis=1)
        ds=directions@seg.T;pc=directions@rel.T
        pp=np.sum(rel*rel,axis=1)
        for mode in range(3):
            if mode==0:
                aa=1.-ds*ds/ss;bb=pc-ds*(ps/ss)
                cc=pp-ps*ps/ss-rad*rad
            elif mode==1:
                aa=1.;bb=pc;cc=pp-rad*rad
            else:
                aa=1.;bb=pc-ds;cc=pp+ss-2*ps-rad*rad
            disc=bb**2-aa*cc
            far=(-bb+np.sqrt(np.maximum(0.,disc)))/np.maximum(.0000001,aa)
            valid=(disc>=0.)&(far>0.)
            if mode==0:
                within=ps+ds*far
                valid&=(within>=0.)&(within<=ss)
            minimum=np.where(valid,far,0.)/np.maximum(.093,t)
            required=np.maximum(required,np.max(minimum,axis=-1))
    allowed=np.minimum(bound,required)
    # Prefer a modest outside/front bounce. Avoid a needless lateral kink,
    # and do not trade a clear path for an alternative that clips the leg.
    cost=allowed*(1.+.19*angle**2)+.071*np.abs(angle)
    cost+=15.*np.maximum(.0,required-bound)
    i=int(cost.argmin())
    return directions[i]*allowed[i]
