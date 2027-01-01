"""I9 | Raise only a free, travelling foot and let it settle early.
The other ball of the foot is the spatial anchor throughout the correction.
"""
import os
from kin12 import *
from sole_field13 import infer_foot,trained
from functools import lru_cache
from scipy.ndimage import maximum_filter1d
from types import SimpleNamespace as NS
@lru_cache(2)
def sole_response(path=None):
    src=Path(path)if path else Path(os.environ['AM12_MODELS'])/'I9/lift.npz'
    return trained(src)

def see(f,t,h):
    j=71 if f['s']<0 else 85
    r={j:ry(f['yaw'])@xyz(f['p'],.0,.0),j+1:ry(f['yaw'])@xyz(f['toe'],.0,.0)}
    p={j:f['ank'],j+1:f['ank']+mv(r[j],L[j+1])}
    marks=ground(p,r,j)
    rate=np.gradient(smooth(marks,.019*h),t,axis=0)
    y=marks[:,:,1]
    level=y.min(1)
    wt=np.exp(-(y-level[:,None])/.005)
    wt/=wt.sum(1,keepdims=True)
    horiz=np.sum(length(flat(rate))*wt,axis=1)
    rise=np.sum(rate[:,:,1]*wt,axis=1)
    # The slowest point near the floor provides a second independent
    # measurement of support, particularly for a pivot on the toes.
    near=np.where(y-level[:,None]<.008,length(flat(rate)),np.inf)
    free=np.min(near,axis=1)
    return NS(y=level,rate=horiz,rise=rise,free=free)
def heel_ready(a,net,variant='learn',gain=1.):
    t=a.t;n=a.hz
    speed=length(flat(np.gradient(smooth(a.root,.091*n),t,axis=0)))
    observed=[see(f,t,n)for f in a.feet]
    amounts=[]
    for j,(f,local)in enumerate(zip(a.feet,observed)):
        z=observed[1-j]
        swing=local.rate;level=local.y
        if variant=='same':low=np.full_like(t,.019)
        elif variant=='bare':low=t*.0
        else:low=np.clip(infer_foot(net,speed,swing,local.rise),.005,.032)
        gate=smoother(swing,.256,1.476)*smoother(local.free,.085,.748)
        # Preserve a planted point even when the free heel twists quickly.
        clearance=(1.-smoother(z.y,.007,.029))
        clearance*=1.-smoother(z.free,.249,.99)
        demand=np.maximum(.0,low-level)*gate*clearance
        if variant=='raw':offset=demand
        else:
            radius=max(1,int(round(n*.023)))
            prior=maximum_filter1d(demand,2*radius+1,mode='nearest')
            offset=smooth(prior,.037*n)
            contact=smoother(smooth(local.free,.014*n),.061,.516)
            near=(1.-smoother(z.y,.008,.032))*contact
            offset*=smoother(near,.004,.628)
        offset=np.clip(offset*gain,.0,.033)
        amounts.append(offset)
    for f,r in zip(a.feet,amounts):f['ank']+=EY*r[:,None]
    a.relief=np.stack(amounts,1)
    return a
