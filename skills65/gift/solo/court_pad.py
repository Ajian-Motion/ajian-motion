"""the public skeleton contact profile for a basketball. Runtime has no access to skin vertices.
The profile is a static calibration, independent of the dribbling skill.
"""
from functools import lru_cache
from pathlib import Path
import numpy as np
from am import unit,mv,expv,par,L,T,xyz,brace12
def articulate(r,s,opening,curl,thumb):
    """Motion is measured about the skin's usual finger hinge, not a world axis."""
    w=9 if s<0 else 35
    normal=unit(np.cross(unit(T[w+1]-T[w+10]),unit(T[w+4]-T[w])))*(-s)
    for n in range(4):
        k=w+1+3*n
        axis=unit(np.cross(L[k+1],normal))
        fold=curl[:,n]
        for j,amt in enumerate((.305,.738,.568)):
            theta=fold*amt+(.011 if j==0 else .023)
            q=expv(axis*theta[:,None])
            if j==0:
                # The fingers separate toward the ball. They remain distinct
                # when straight, especially at full extension of the elbow.
                q=q@expv(normal*((1.5-n)*s*opening)[:,None])
            r[k+j]=r[par[k+j]]@q
    for i in range(3):
        j=w+13+i
        bend=(.28 if i==0 else .34 if i==1 else .25)*thumb+.065
        r[j]=r[par[j]]@xyz(-bend*.55,s*bend*.5,-s*bend*.38)
@lru_cache(maxsize=1)
def table():
    with np.load(Path(__file__).parent/'weights'/'court_palm.npz',allow_pickle=False)as f:return dict(f)
def params(s,radius):
    z=table()
    q=z['R'if s>0 else 'L']
    return np.array([np.interp(radius,z['radius'],col)for col in q.T])
def touch(d,hand,drop):
    a=d.actor;s=d.request.hand;radius=d.request.radius
    w=9 if s<0 else 35
    fg=brace12.support_plane(s)
    u=params(s,radius)
    lag=.018*drop+.01*np.cos(d.features[:,0]*np.pi*2.)
    articulate(a.r,s,u[3]+.011*drop,u[None,4:8]+lag[:,None],u[8]+.038*drop)
    # Center and local contact normal determined by a sphere fit checked on both hands.
    center=fg.frame@u[:3]
    v=center-fg.origin
    axis=mv(hand,unit(v))
    return a.at(w)+mv(hand,center)-radius*axis,axis
