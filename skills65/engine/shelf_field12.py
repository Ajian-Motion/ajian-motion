"""Supplement the T pickup model with a lower-body and placement field.
A coordinate label helps distinguish the shelf levels. The target is resolved
on the actual character after the model has predicted the broad posture."""
from recover_field12 import *
LEVEL_NAMES=('lean','side','turn','roll','height','x','z','knee','freeKnee','wrist','coast','free','drop','elbow','head')
def height_query(height,lead,placing):
    z=np.clip((1.04-height)/.68,-.78,1.089)
    v=float(lead);p=float(placing)
    return np.array([1.,z,v,p,z*z,z*v,p*z,p*v,z*z*v,z*z*p])
@lru_cache(1)
def shelf_field():
    with np.load(model_folder()/'I1/shelf.npz',allow_pickle=False)as r:return dict(r)
def shelf_curve(u,y,lead,placing):
    m=shelf_field()
    f=height_query(y,lead,placing)
    b=np.tensordot(f,m['weight'],axes=1)
    z=phase_terms((u+1.)/2.51,len(b))@b
    return dict(zip(LEVEL_NAMES,z.T))
