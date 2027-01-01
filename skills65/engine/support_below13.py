"""Conditional low-reach response. Aggregate task space coefficients."""
import os
import numpy as np
from pathlib import Path
from functools import lru_cache
def low_basis(y,front,side,width,stride,prior,order):
    y,f,s,w,d,h=np.broadcast_arrays(y,front,side,width,stride,prior)
    a=np.clip((y-.551)/.268,-1.19,1.15)
    b=np.clip((f-.427)/.217,-1.1,1.23)
    c=np.clip((s-.124)/.271,-1.1,1.1)
    e=np.clip((w-.322)/.243,-1.34,1.152)
    g=np.clip((d-.243)/.23,-1.129,1.156)
    p=np.clip((h-.741)/.197,-1.918,.963)
    t=np.ones_like(a)
    values=[t]
    if order>=1:values.extend([a,a**2])
    if order>=2:values.extend([b,c,e,g])
    if order>=3:values.extend([p,p*a])
    if order>=4:values.extend([b*b,c*c,b*a,e*a,g*a,b*c,c*a,p*b,p*e,p*g,p**2])
    return np.stack(values,-1)
@lru_cache(None)
def below_model(path=None):
    p=Path(path)if path else Path(os.environ['AM12_MODELS'])/'I4'/'support_low.npz'
    with np.load(p,allow_pickle=False)as w:return dict(w)
def support_aim(y,front,side,width,stride,prior,model=None):
    w=below_model()if model is None else model
    x=low_basis(y,front,side,width,stride,prior,int(w['order']))
    return x@w['weights']
