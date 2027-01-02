"""Select a coherent phase for several aquatic transitions jointly.
The map is a scalar cost per phase bin, not a pose or latent trajectory.
"""
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicSpline
from functools import lru_cache
@lru_cache(1)
def costs():
    return np.load(Path(__file__).resolve().parent/'weights/phase.npy',allow_pickle=False)
def schedule(t,knots,phase,offset,scale=1.):
    center=.67*knots[1:-1:2]+.33*knots[2:-1:2]
    grid=np.r_[t[0],center,t[-1]]
    ph=np.interp(grid,t,phase)
    tab=costs()
    n=tab.shape[1]
    # Relative phase freedom is continuous across events. Fix both ends
    # exactly, and discourage changing tempo to accommodate a cue.
    options=np.arange(-n+1,n)/n
    z=options[:,None]-options[None,:]
    loss=np.full(len(options),np.inf);zero=n-1
    loss[zero]=0.
    back=[]
    for i in range(5):
        stride=ph[i+1]-ph[i]
        cost=loss[None,:]+scale*(8.2/stride)*z*z
        cost[np.abs(z)>.327*stride]=np.inf
        back.append(np.argmin(cost,axis=1))
        loss=cost.min(axis=1)
        if i<4:
            # Unwarped event clock has integer lap counts. Translate the
            # cost bins by the requested initial cycle fraction.
            loc=((options+offset+.5)*n)%n
            low=loc.astype(int)%n;w=loc-np.floor(loc)
            loss+=tab[i,low]*(1-w)+tab[i,(low+1)%n]*w
    chosen=[zero]
    for j in back[::-1]:chosen.insert(0,j[chosen[0]])
    delta=options[chosen]
    spline=CubicSpline(ph,delta,bc_type='clamped')
    # Preserve a strictly advancing clock, even for extreme new schedules.
    rate=np.max(np.abs(spline(phase,1)))
    return phase+spline(phase)*min(1.,.345/max(1e-7,rate))
