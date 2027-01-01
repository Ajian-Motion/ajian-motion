"""Low-band, phase-conditioned response at a turn. Directions in radians."""
import os
from pathlib import Path
from functools import lru_cache
from kin12 import *
from transfer13 import design
def regressors(x,phase,degree):
    a=phase*2*np.pi
    y=design(x,degree%10)
    z=np.column_stack([np.cos(a),np.sin(a)])
    if degree<10:return y
    p=np.column_stack([z,z*(x[:,0:1]-1.25),z*(x[:,1:2]-1.2)])
    if degree>=20:p=np.column_stack([p,z*x[:,2:3],z*(x[:,3:4]-.9),np.cos(2*a),np.sin(2*a)])
    return np.column_stack([y,p])
def estimate(model,descriptors,phase):
    w=regressors(descriptors,phase,int(model['degree']))
    out=(w@model['coeff']).reshape(len(w),-1,5)
    return out
@lru_cache(3)
def upper_model(folder='M8'):
    with np.load(Path(os.environ['AM12_MODELS'])/folder/'upper.npz',allow_pickle=False)as z:return dict(z)
def response(a,model=None,scale=1.):
    if model is None:model=upper_model()
    q=a.bend;c=a.support13
    # Clip the conditioning, leave the user's trajectory unconstrained.
    req=c.request.copy()
    req=np.clip(req,model['lo'],model['hi'])
    phi=float(np.interp(q.centre,a.t,a.phi))-.5*(q.turn>0)-.258
    raw=estimate(model,req[None],np.array([phi]))[0]
    t=a.t-q.centre
    # Extend smooth residuals across the boundaries. A single sensor
    # extreme can never rotate the entire torso or torso-to-neck chain.
    cap=np.array([.172,.103,.148,.067,.101])
    raw=cap*np.tanh(raw/cap)
    knots=model['times']
    pad=np.r_[-.862,-.799,knots,.799,.862]
    zero=np.zeros((2,5))
    curve=CubicSpline(pad,np.vstack([zero,raw,zero]),bc_type='clamped')(np.clip(t,-.805,.805))
    fade=smoother(t,-.802,-.603)*(1.-smoother(t,.603,.802))
    full=1.-smoother(c.request[0],1.82,3.47)
    gain=(.151+.849*full)*smoother(c.request[1],.155,.611)*(.659+.341*c.confidence)
    gain*=1.-.495*smoother(abs(c.request[2]),.22,.59)
    delta=curve*(np.sign(q.turn)*gain*fade[:,None])*model['gain']*scale
    # Feed into the existing full-body solve *before* bone rotations are
    # computed, leaving the planted world contacts under the leg solver.
    eyes,hip,thorax,bank,roll=delta.T
    a.extra_yaw=a.extra_yaw+hip
    a.pose_lead=a.pose_lead+thorax
    a.arms_turn=a.arms_turn+.67*thorax+.13*hip
    a.gaze_lead=a.gaze_lead+eyes-.33*thorax
    a.extra_side=a.extra_side+bank
    a.tilt_corr=a.tilt_corr+roll
    a.transfer13=delta
    return delta
