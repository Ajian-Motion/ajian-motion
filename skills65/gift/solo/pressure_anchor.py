"""Pressure-foot placement before knee IK. Each support interval owns one
constant point in world space. Optimize that point over the entire step,
rather than lowering the pelvis whenever the previous planted foot falls behind.
"""
import numpy as np
from am import mv,flat,L,length,V,LEG
def adapt_step(actor,index,ank,stance,q,*,clearance=.006,steps=11,max_correction=.231,minimum=None):
    hip=actor.root+mv(actor.r[1],L[index])
    v=flat(hip-ank)
    cap=length(L[index+1])+length(L[index+2])-.0056
    if minimum is not None:
        cap=np.minimum(cap,np.sqrt(length(L[index+1])**2+length(L[index+2])**2+2.*length(L[index+1])*length(L[index+2])*np.cos(minimum)))
    h=np.maximum(.0,hip[:,1]-ank[:,1]-clearance)
    r=np.sqrt(np.maximum(.015,cap**2-h*h))
    d=(stance-stance.min()).astype(int)
    n=int(d.max())+2
    out=np.zeros((n,2))
    left=1.-q; right=q
    weights=left**2+right**2
    def sums(x):
        return np.bincount(d,weights=x*left,minlength=n)+np.bincount(d+1,weights=x*right,minlength=n)
    def expand(c):
        return c[d]*left[:,None]+c[d+1]*right[:,None]
    # A few highly stretched frames should not lose out to an otherwise well-positioned foot.
    # Use an increasing radial penalty; no corrective offsets are applied during support.
    for _ in range(steps):
        offset=v-expand(out)
        dx=length(offset)
        gap=np.maximum(.0,dx-r)
        if gap.max()<.00051:break
        w=np.minimum(gap/.017,18.)**2
        ratio=(gap*w/np.maximum(dx,.001))/weights
        # A far landing cannot pull the previous footprint backwards at toe-off.
        # Allocate each constraint to the anchor with the greater local influence.
        def nearby(x):
            return np.bincount(d,weights=x*left**3,minlength=n)+np.bincount(d+1,weights=x*right**3,minlength=n)
        effort=np.column_stack([nearby(ratio*offset[:,i])for i in (0,1)])
        out+=.83*effort/(nearby(w)[:,None]+.013)
        out*=np.minimum(1.,max_correction/np.maximum(.001,length(out)))[:,None]
    shift=expand(out)
    return V(shift[:,0],.0,shift[:,1])
