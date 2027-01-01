"""M7 fitted, mirrored pass-to-pass responses with signed elevation.
No activity names or trajectory IDs are looked up by the evaluator.
"""
from phase12 import *
def basis(tread,rise,seconds,run=0.,turn=0.,sport=.68):
    # treads are local (including a skipped stair). No height at world origin.
    g=np.sign(rise)
    y=np.clip((np.abs(rise)-.222)/.148,-.79,1.6)
    depth=np.clip((tread-.352)/.236,-.68,1.6)
    cadence=np.clip((.43-seconds)/.224,-1.79,1.2)
    k=np.clip(np.asarray(turn)/.488,-1.18,1.18)
    s=np.asarray(sport)-.5
    v=np.asarray(run)-.27
    z=[1.,g,y,depth,cadence,v,k,abs(k),s]
    z+=[g*j for j in (y,depth,cadence,v,k,abs(k),s)]
    z+=[y*cadence,cadence**2,v*s,y*s,cadence*s,v*k]
    return np.stack(np.broadcast_arrays(*z),-1)
@lru_cache(1)
def steps():
    with np.load(model_folder()/'M7/steps.npz',allow_pickle=False)as t:return dict(t)
def evaluate(d,r,seconds,run=0.,turn=0.,sport=.68):
    theta=basis(d,r,seconds,run,turn,sport)
    m=steps()
    return np.einsum('...k,kmu,tm->...tu',theta,m['coef'],m['basis'],optimize=True)
def period(d,r,run=0.,sport=.68):
    # Robust estimate of step duration. The ranges overlap for jogging
    # one step and walking two treads at a time.
    z=steps();xr=basis(d,r,np.asarray(d)*0.+.43,run,0.,sport)
    val=xr@z['tempo']
    w=np.clip(np.asarray(run),0.,1.)
    return limit(val,.335-.118*w,.647-.273*w,.027)
def point(q,i,f):
    c=(np.clip(f,-1.,1.)+1.)*.5*(q.shape[1]-1)
    b=np.minimum(c.astype(int),q.shape[1]-2)
    return mix(q[i,b],q[i,b+1],(c-b)[...,None])
def decode(poses,side,phase,origin):
    """At pass 0 the right leg receives weight. Account for both neighbouring
    placements during the transition, flipping axes just once per sample."""
    z=steps()
    k=phase-origin
    i=np.floor(k).astype(int);w=k-i
    p=poses.copy()
    left=side<0.
    p[left]=p[left][:,:,z['mirror']]*z['sign'][None,None,:]
    v=mix(point(p,i,w),point(p,i+1,w-1.),ease(w,0.,1.)[:,None])
    return dict(zip(z['keys'].tolist(),v.T))
