"""Pace as a smooth distribution of distance around an exchange.
The learned curve predicts wrist progress, never positions or keyframes."""
import os
from return_field13 import *
PHASE=np.linspace(0.,1.,41)
def action_basis(row,terms):
    a=feature_group(*row)
    simple=np.stack([a[...,0],a[...,9],a[...,11],a[...,21]],axis=-1)
    if terms==1:return a[...,9:10]
    if terms==4:return simple
    if terms==8:return np.concatenate([simple,a[...,[2,3,4,5]]],axis=-1)
    raise ValueError('Unrecognised curve regressor')
def pose_basis(u,n):
    knots=np.r_[np.zeros(3),np.linspace(.0,1.,n-2),np.ones(3)]
    return BSpline(knots,np.eye(n),3)(np.clip(u,.0,1.))
@lru_cache(1)
def pace_data():
    with np.load(Path(os.environ['AM12_MODELS'])/'Passing/meter.npz',allow_pickle=False)as data:return dict(data)
def expected(row,w=None,u=PHASE):
    if w is None:w=pace_data()
    a=action_basis(row,len(w['center']))
    z=np.clip((a-w['center'])/w['scale'],-2.4,2.41)
    b=(z@w['matrix']+w['bias']).reshape(*z.shape[:-1],2,-1)
    v=np.maximum(.036,np.einsum('tb,...db->...dt',pose_basis(u,b.shape[-1]),b))
    return v/np.maximum(.01,np.trapz(v,u,axis=-1)[...,None])
