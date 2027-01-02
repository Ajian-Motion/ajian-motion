"""Anticipate leg space before releasing a ball on a bend.
The ball has two free flights. A change of horizontal direction is allowed at the
floor only. No upper-body edit may change a planted foot or travel speed.
"""
import numpy as np
from scipy.ndimage import gaussian_filter1d,maximum_filter1d

def envelope(d,ball,*,extra=.009):
    here=d.actor;spec=d.request
    s=spec.hand
    # A small swept-volume model for proximity checks, not a skin collider.
    j=83 if s>0 else 69
    pairs=[(here.at(t),here.at(t+1),radius)for start in (j,152-j)
           for t,radius in zip(range(start,start+3),(.076,.049,.067))]
    spread=d.basis[:,:,0]*s
    q=np.zeros(len(ball))
    for start,end,radius in pairs:
        line=end-start
        c=ball-start;rad=spec.radius+radius+extra
        side=np.einsum('ij,ij->i',line,spread)
        X=np.einsum('ij,ij->i',c,spread)
        v=c-X[:,None]*spread
        u=line-side[:,None]*spread
        length=np.sum(u*u,axis=-1)
        t0=np.einsum('ij,ij->i',v,u)/np.maximum(length,.00001)
        # The outermost point need not belong to the closest segment parameter.
        # Projection in the forward/up plane leaves an interval along the lateral axis.
        width=rad**2-np.sum((v-u*t0[:,None])**2,axis=1)
        adjust=side*np.sqrt(np.maximum(.0,width)/np.maximum(length*(length+side*side),1.e-9))
        t=np.clip(t0+adjust,.0,1.)
        resid=rad**2-np.sum((v-u*t[:,None])**2,axis=1)
        allowance=np.where(resid>0.,np.maximum(.0,side*t+np.sqrt(np.maximum(resid,.0))-X),.0)
        q=np.maximum(q,allowance)
    return q
def anticipate(d,cap=.074):
    q=envelope(d,d.ball.center)
    handled=q*d.touches
    q2=handled.copy()
    # Request more shoulder room only if the uncorrected trajectory approaches
    # the leg. Both the rebound before and the one after a bend contribute.
    for e in d.bounces:
        i,j,b=e.a,e.b,e.floor
        req=q[i:j+1].max()
        balance=np.clip(req*.37,.0,cap*.864)
        q2[i:j+1]=np.maximum(q2[i:j+1],balance)
        q2[i]=max(q2[i],balance);q2[j]=max(q2[j],balance)
    bias=1.06*gaussian_filter1d(maximum_filter1d(q2,24,mode='nearest'),6.65,mode='nearest')
    d.required_space=q
    return np.clip(bias,.0,cap)
def slide_impact(d,*,limit=.209,traction=.328):
    q=d.ball.center.copy()
    req=envelope(d,q,extra=.006)
    axis=d.basis[:,:,0]*d.request.hand
    out=[]
    for e in d.bounces:
        i,j,b=e.a,e.b,e.floor
        k=np.arange(i,j+1)
        t=np.minimum((k-i)/(b-i),(j-k)/(j-b))
        # Tangential impulse must remain bounded relative to the vertical impact.
        n=np.sum(axis[k]*axis[b],axis=1)
        needed=np.max(req[k]/np.maximum(.26,t*n))
        impulse=(1./(b-i)+1./(j-b))*60.
        normal_impulse=e.up*(1.+1./e.restitution)
        strength=min(limit,normal_impulse*traction/impulse,needed)
        step=axis[b]*strength
        if d.request.expert=='court_route' and strength>=.195:
            from bounce_turn import horizontal_turn
            step=horizontal_turn(d,q,e,k,t,axis[b],strength,min(limit,normal_impulse*traction/impulse))
            strength=np.linalg.norm(step)
        q[k]+=t[:,None]*step
        out.append([float(needed),float(strength),float(strength*impulse)])
    d.tangents=np.array(out);d.ball.center=q
    return d
