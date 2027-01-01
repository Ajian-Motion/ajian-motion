"""One coordinated movement field for advancing, braking and reversing.
The runtime evaluates smooth functions of gait, applied effort and phase.
No example lookups, no camera choices and no training file access.
"""
import os
from kin12 import *
from phase12 import limit
from scipy.interpolate import BSpline
from pathlib import Path
from functools import lru_cache
from dataclasses import dataclass,replace

NODES=(1,2,3,4,5,6,7,8,9,32,33,34,35,69,70,71,72,83,84,85,86)
NIDX=[index[k]for k in NODES]
MIRROR={k:k+26 for k in range(6,25)}
MIRROR.update({k:k+14 for k in range(69,73)})
MIRROR.update({v:k for k,v in MIRROR.items()})
H=np.diag([-1.,1.,1.])
@lru_cache(1)
def coeffs():
    with np.load(Path(os.environ['AM12_MODELS'])/'M9R3/rotation.npz',allow_pickle=False)as z:return dict(z)
def basis(u,knots):
    n=len(knots)-4
    return BSpline(knots,np.eye(n),3,extrapolate=False)(np.clip(u,knots[3],knots[-4]))
def closest(m):
    a,s,b=np.linalg.svd(m)
    c=a@b
    invalid=np.linalg.det(c)<.0
    if invalid.any():
        a[...,2]*=np.where(invalid,-1.,1.)[...,None]
        c=a@b
    return c
def reverse_features(speed,sprint,effort,anticipate):
    return np.array([1.,sprint-.5,(speed-3.97)*.93,(effort-37.)/12.,(anticipate-.164)/.109])
def profile(q):
    speed=q.speed
    power=ease(speed,2.42,4.03)
    early=.089+.141*q.urgency
    effort=21.+19.7*power+31.*(q.lean-.859)+12.2*(q.drive-.93)
    return reverse_features(speed,power,limit(effort,22.,51.,.47),early)
def time_scale(q):
    return np.clip((.957+.053*q.urgency+.011*(.5*q.speed+.5*q.exit-3.62))*(.56+.44*q.tempo),.897,1.127)
def skeleton(local_r,position):
    q=tr(B[par[ids]])@local_r@B[ids]
    return np.column_stack([position,qtime(quat(q)).reshape(len(q),-1)])
def mirror(x):
    s=local(x)
    paired=[index[MIRROR.get(k,k)]for k in ids]
    return skeleton(H@s[:,paired]@H,mv(H,x[:,:3]))
def decode(m,t,F):
    curve=basis(t,m['knots']) @ np.tensordot(F,m['beta'],axes=(0,0))
    n=len(NODES)*9
    rotation=closest(curve[:,3:3+n].reshape(-1,len(NODES),3,3))
    return curve[:,:3],rotation,curve[:,3+n:]
def rate_hint(m,F):
    return np.asarray(F)@m['rates']
def travel(q,t,model=None,style=None):
    m=coeffs()if model is None else model
    w=profile(q)if style is None else style
    k=time_scale(q)
    u=t*k
    root,rot,extra=decode(m,u,w)
    v0,v1=rate_hint(m,w)
    # Scale the relative acceleration path, preserving the apex displacement.
    idx=np.argmin(abs(t))
    root-=root[idx]*[1.,0.,1.]
    gain0=limit(q.speed/(max(2.36,v0)*k),.719,1.29,.029)
    gain1=limit(q.exit/(max(1.92,v1)*k),.65,1.35,.022)
    root[:,2]*=mix(gain0,gain1,smoother(u,-.126,.13))
    # Spread the small residual in angle around the reversal plane.
    off=ry((abs(q.degrees)-180.)*RAD*smoother(u,-.333,.434))
    rot[:,0]=off@rot[:,0]
    root=mv(off,root)
    return root,rot,extra
