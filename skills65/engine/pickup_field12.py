"""Learned reach and follow-through. A task specifies height, hand side,
how far it is and how urgent it is. The returned fields are in metres and
radians. They describe population-level timing and coordination, not clips."""
from recover_field12 import *
PICK_CHANNELS=('rootX','rootY','rootZ','incline','lean','twist','roll','leadShoulder',
  'chestX','chestY','chestZ','wristX','wristY','wristZ','elbow','lift','stanceX','stanceZ',
  'freeX','freeY','freeZ','foreX','foreY','foreZ','opening','foreSide','foreUp','foreReach',
  'upperSide','upperUp','upperReach','progress','deviation','arc','retHeight','retDepth')
PICK_PARAMS=('reach','opened','fold','step','ankle','arm','travel','support','sweep','propel','ahead','withdraw','rise')
def reach_coords(height,lateral,near,urgency,low=.0):
    z=float(np.clip((height-.986)/.678,-1.36,1.07))
    side=float(np.clip(lateral,.0,1.))
    close=float(np.clip(near,.0,1.))
    a=float(np.clip(urgency,.0,1.))
    down=float(np.clip(low,.0,1.))
    return np.array([1.,z,side,close,a,down,z*z,z*side,z*close,side*close,
        a*side,a*z,a*close,side*down,down*z,z*z*side,z*side*close,down*z*side])
@lru_cache(1)
def retrieval():
    with np.load(model_folder()/'I1/reach.npz',allow_pickle=False)as z:return dict(z)
def reach_parameters(height,lateral,near,urgency,low=.0):
    v=reach_coords(height,lateral,near,urgency,low)
    z=retrieval()
    return dict(zip(PICK_PARAMS,v@z['params']))
def pick_curves(u,height,lateral,near,urgency,low=.0,variation=None):
    a=reach_coords(height,lateral,near,urgency,low)
    z=retrieval()
    b=np.tensordot(a,z['curve'],axes=1)
    if variation is not None:b+=np.tensordot(variation,z['modes'],axes=1)
    value=phase_terms((np.asarray(u)+1.)/4.2,len(b))@b
    return dict(zip(PICK_CHANNELS,value.T))
