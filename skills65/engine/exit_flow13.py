"""I9 | Ease a long recovery step without slowing down the load.
For a planted-to-free transition only, use a restrained correction of
the longitudinal component and retain heel/toe roll and lateral arcs.
"""
from kin12 import *
from transfer_foot13 import central_marker,bursts
def assist(a,shape=.0,scale=1.,pad=.008,first=True,source=None):
    if not a.walking:return
    t=a.t;h=a.hz
    count=0;cor=[]
    for f,j in zip(a.feet,(71,85)):
        if first and a.launch[1].s!=f['s']:continue
        rot={j:ry(f['yaw'])@xyz(f['p'],.0,.0),j+1:ry(f['yaw'])@xyz(f['toe'],.0,.0)}
        pos={j:f['ank'],j+1:f['ank']+mv(rot[j],L[j+1])}
        floor=ground(pos,rot,j)
        track=central_marker(pos,rot,j)
        for s in bursts(track,t,floor):
            # Only restore movement on strokes where a long hold has
            # forced a fast catch-up. Never drag the planted foot.
            if first and not t[s.m]-.06<a.launch[1].peak<t[s.n]+.06:continue
            speed=s.speed
            busy=ease(speed,2.822,4.583)*ease(s.speed*s.duration/s.distance,1.806,2.218)
            if busy<.002:continue
            region=s.region
            w=s.fraction
            goal=smoother(w,.0,1.)
            if source is not None:
                from transfer_foot13 import predict_progress
                v=length(flat(a.root[s.n]-a.root[s.m]))/s.duration
                omega=wrap(f['yaw'][s.n]-f['yaw'][s.m])
                goal=mix(goal,predict_progress(s,source,omega,v),shape)
            elif shape:
                goal=mix(goal,ease(w,.0,1.),shape)
            # The leading edge of the velocity change is smoothed and
            # starts only after the toe has risen.
            expand=smoother(w,.0,.105)*smoother(1.-w,.0,.121)
            quiet=smoother(s.above,.0008,pad+.001)
            rel=(goal-s.base)*s.distance
            boost=smooth(.183*np.tanh(rel/.183),.047*h)
            v0=boost*expand*quiet*scale*busy
            v1=np.zeros_like(t);v1[region]=v0
            final=smooth(v1,.027*h)
            f['ank']+=s.axis*final[:,None]
            cor.append(dict(at=t[s.m],end=t[s.n],shift=np.max(abs(final)),s=f['s'],speed=s.speed))
            if first:break
    a.swingProbes=cor
