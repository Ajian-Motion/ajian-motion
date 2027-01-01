"""S4 | low-order periodic coordination, evaluated at continuous rung phase.
Phase zero is the arrival of the left foot. One phase unit advances one
support leg. Incoming and outgoing strides need not be periodic."""
from vault_field12 import CORE,near_rotation
from action12 import *

def periodic(u,order=3):
    v=np.arange(1,order+1)*np.pi*u[...,None]
    return np.concatenate([np.ones((*u.shape,1)),np.cos(v),np.sin(v)],axis=-1)
def variation(bpm,rise,mode='plant'):
    # The two recorded support strategies lead with different limbs.
    # Keep them identifiable even in the overlapping range of step height.
    return np.array([1.,np.clip((rise-.323)/.214,-.421,1.13),np.clip((bpm-122)/60.,-.88,.974),1. if mode=='plant'else -1.])
@lru_cache(1)
def rung_data():
    with np.load(model_folder()/'S4/rung.npz',allow_pickle=False)as z:return dict(z)
def rung_field(u,interval,rise,strength=1.,variation_seed=None):
    q=rung_data()
    B=np.tensordot(variation(60./interval,rise),q['weights'],axes=1)
    if variation_seed is not None:B+=np.tensordot(variation_seed,q['resid'],axes=1)
    B[1:]*=strength
    h=periodic(u)@B
    r=dict(zip(CORE,np.moveaxis(near_rotation(h[:,3:].reshape(len(u),-1,3,3)),1,0)))
    return h[:,:3],r
def progress(u,s):
    # Rungs on one side are two phase units apart. Return the support
    # level relative to the first rung instead of repeating an animation.
    u0=float(s>0)
    nextlev=2.*np.ceil((u-u0)/2.)+u0
    rel=u-nextlev
    return nextlev-2.+2.*smoother(rel,-.933,-.053)

