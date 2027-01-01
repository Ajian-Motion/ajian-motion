"""Task-aware stop response. No example frames or identifiers are stored."""
import os
from pathlib import Path
from functools import lru_cache
import numpy as np
from types import SimpleNamespace as NS
NAMES=('entry','tail','reach','width','offset','bow','absorb','through','last','pitch','brakeAt','lower','high')
CURVES=('speed','torso','knee','hip')
SLOTS=len(NAMES)
POINTS=21
def condition(speed,side,loss,air):
    v=np.clip(np.asarray(speed),.89,5.8)
    c=np.clip(np.asarray(side),0.,1.)
    r=np.clip(np.asarray(loss),0.,1.)
    f=np.clip(np.asarray(air),0.,1.)
    pace=(v-2.36)/1.31
    quick=np.clip((v-1.48)/1.16,0.,1.)
    heavy=np.clip((v-3.27)/1.52,0.,1.)
    return np.stack(np.broadcast_arrays(pace,quick,heavy,c,pace*c,r,r*quick,f,f*quick),axis=-1)
@lru_cache(1)
def model():
    with np.load(Path(os.environ['AM12_MODELS'])/'Settle/impulse.npz',allow_pickle=False)as a:return dict(a)
def estimate(F,x):
    return np.clip(((x-F['avg'])/F['spread'])@F['W']+F['base'],F['min'],F['max'])
def plan(v,side=0.,loss=0.,air=0.,net=None):
    q=estimate(net if net is not None else model(),condition(v,side,loss,air))
    values=dict(zip(NAMES,q[:SLOTS]))
    values.update(zip(CURVES,np.split(q[SLOTS:],len(CURVES))))
    out=NS(**values)
    # Project the predicted running speed onto a smooth non-increasing trend.
    # Gait phases and body movement retain the within-step oscillation.
    b=np.minimum.accumulate(np.clip(out.speed,.0,1.))
    selection=np.linspace(-1.,1.,len(b))
    i=len(b)//2
    a=np.clip((b-b[i])/max(.07,b[0]-b[i]),.0,1.)
    c=np.clip((b-b[-1])/max(.07,b[i]-b[-1]),.0,1.)
    out.speed=np.where(selection<0,.5+.5*a,.5*c)
    return out
