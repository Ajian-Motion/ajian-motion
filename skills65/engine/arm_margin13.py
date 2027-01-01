"""Reserve room for a passing thigh while the free arm releases."""
from kin12 import *
from action12 import envelope
def reserve(x,t,w,level=.091):
    p,r=fk(x)
    h=1./np.median(np.diff(t))
    active=level*np.asarray(w)
    pair=p[33]-p[7]
    side=unit(pair*[1.,0.,1.])
    out=x.copy()
    for j,l,s in [(7,69,-1),(33,83,1)]:
        distal=p[j+2]+mv(r[j+2],1.24*(T[j+6]-T[j+2]))
        fore=p[j+2]
        # Five positions along the palm. Decompose clearance into a
        # sideways and a residual distance to avoid flaring a hand in front.
        offset=distal-fore
        leg=p[l+1]-p[l]
        action=fore-p[l]
        lateral=s*side
        gaps=[]
        for u in (.0,.25,.5,.75,1.):
            delta=action+offset*u
            along=np.clip(dot(delta,leg)/dot(leg,leg),.0,1.)
            v=delta-along[:,None]*leg
            signed=dot(v,lateral)
            rem=dot(v,v)-signed**2
            miss=np.sqrt(np.maximum(.0,active**2-rem))-signed
            dist=length(v)
            miss=np.minimum(miss,1.57*np.maximum(.0,active+.007-dist))
            gaps.append(np.maximum(.0,miss))
        peak=envelope(np.max(gaps,axis=0)-.0004,h*.138,.00072)
        peak=smooth(peak,h*.036)
        forward=unit(cross(side,EY))
        arm=fore-p[j]
        amp=np.clip(peak*1.252/np.maximum(.284,-arm[:,1]),.0,.232)
        amp*=ease(active,.0,.017)
        rotate=expv(forward*(amp*s)[:,None])
        target=tr(B[par[j]])@tr(r[par[j]])@rotate@r[j]@B[j]
        delta=quat(target)
        start=3+4*index[j]
        src=x[:,start:start+4]
        delta=np.where((dot(src,delta)<0.)[:,None],-delta,delta)
        out[amp>.00007,start:start+4]=delta[amp>.00007]
    return fixq(out)
