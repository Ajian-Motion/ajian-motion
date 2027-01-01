"""Project the first freed step against the actual supporting sole.
Do not replace either foot's planted interval with a resampled body clip.
"""
from freight13 import *
from swing_load13 import see
from scipy.interpolate import PchipInterpolator
def support_arc(a,bias=.74,clock=.77,drop=.37,level=.0):
    if not a.p.walk_off:return
    t=a.t;h=a.hz;t0=a.u
    first,second=a.leave.b.launch
    start=first.first+a.leave.t
    burst=first.peak+a.leave.t;end=first.last+a.leave.t
    period=second.peak-first.peak
    k=np.argmin(abs(t-burst))
    frame=burst-.02
    swing=shoe(a.feet,first.s)
    stand=shoe(a.feet,-first.s)
    support=.55*stand['ank']+.45*ball(stand)
    base=a.root.copy()
    original=a.r.copy()
    direction=base[k]-support[k];direction[1]=0.
    reach=length(direction);axis=unit(direction)
    early=length(flat(base[int(np.clip(k-round(h*.184),1,len(t)-1))]-support[int(np.clip(k-round(h*.184),1,len(t)-1))]))
    lag=max(.29,period)
    closeness=ease(reach,.156,.284)
    # Observe the actual height and achievable speed of the travelling foot.
    # Keep its rocking motion and limit the time spent above the tread.
    sample=see(swing,t,h)
    mid=(t>=start)&(t<=end)
    peak=float(np.max(sample.y[mid]))
    lift=(sample.y>.015)&mid
    duration=np.sum(lift)/h
    target=np.clip(.531*lag,.272,.428)
    surplus=np.clip((duration-target)/max(duration,.211),.0,.423)
    delta=.049*clock*closeness
    pivot=burst-delta
    oldfrom,oldto=start-.024,end+.012
    newfrom=oldfrom+.831*clock*surplus*(burst-oldfrom)-delta*.504
    newto=oldto-.896*clock*surplus*(oldto-burst)-delta
    # Interpolate ball position, pitch, and direction on a single clock
    # with shoulder room on the supporting leg before and after flight.
    phase=np.array([oldfrom-.257,oldfrom,burst,oldto,oldto+.227])
    new=np.array([phase[0],newfrom,pivot,newto,phase[-1]])
    if clock and np.all(np.diff(new)>.064):
        active=(t>new[0])&(t<new[-1])
        at=np.where(active,PchipInterpolator(new,phase)(np.clip(t,new[0],new[-1])),t)
        loc=ball(swing)
        point=np.stack([np.interp(at,t,w)for w in loc.T],1)
        for key in ('p','toe','yaw','pole'):
            value=swing[key]
            if key in ('yaw','pole'):value=np.unwrap(value)
            swing[key]=np.interp(at,t,value)
        place_ankle(swing,point)
    free=see(swing,t,h)
    decrease=min(.465,drop*ease(peak,.033,.059))
    toe=smoother(t,oldfrom-.101,pivot-.125)*(1.-smoother(t,pivot+.089,oldto+.022))
    swing['ank']-=EY*(toe*decrease*np.maximum(.0,free.y-.009))[:,None]
    # The pelvis goes toward the standing foot before the opposite foot
    # leaves. Entry and the release frame are unchanged.
    rel=(t-frame)/lag
    go=smoother(t,max(t0+.103,frame-.677),frame-.078)
    out=1.-smoother(rel,-.073,1.065)
    drift=np.clip((reach-.173)*bias,.0,.094)
    side=go*out*drift
    a.root-=axis*side[:,None]
    # Bring part of the compression into the preceding load transfer.
    sag=level*closeness*smoother(t,t0+.102,frame-.082)*(1.-smoother(t,frame+.041,frame+.46))
    a.root-=EY*sag[:,None]
    correction=with_legs(a,a.root)
    prior=smoother(t,t0+.035,t0+.193)*(1.-smoother(rel,1.038,1.432))
    a.root=combine(base,a.root,prior)
    for j in (69,70,71,72,83,84,85,86):
        a.r[j]=blend(original[j],a.r[j],prior)
    a.supportShift=side;a.exitCorrection=correction
