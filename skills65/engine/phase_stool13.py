"""Support-conditioned response for leaving a raised seat.
The runtime data contains regression coefficients only."""
import os
from pathlib import Path
from functools import lru_cache
import numpy as np
from chair_field12 import phase_terms
def condition(angle,bar,step,order):
    a,b,t=np.broadcast_arrays(angle,bar,step)
    y=np.clip((a-89.)/34.,-1.24,1.39)
    h=np.clip((b-.218)/.068,-1.15,1.23)
    d=np.clip((t-.933)/.34,-1.26,1.46)
    values=[np.ones_like(y),y,h,d]
    return np.stack(values[:order],axis=-1)
@lru_cache(None)
def lessons(path=None):
    target=Path(path) if path else Path(os.environ['AM12_MODELS'])/'I5/transfer.npz'
    with np.load(target,allow_pickle=False)as r:return dict(r)
def side_response(u,angle,bar,step,model=None):
    if model is None:model=lessons()
    beta=model['weights']
    origin,span=model['domain']
    q=condition(angle,bar,step,beta.shape[0])
    w=np.tensordot(q,beta,axes=([-1],[0]))
    b=phase_terms((np.asarray(u)-origin)/span,beta.shape[1])
    return dict(zip(model['keys'].tolist(),(b@w).T))
