"""Conditioned response of pelvis, trunk and load path for a two-handed lift.
Stores aggregate ridge coefficients. No example frames or source IDs at runtime.
Heights are expressed at the hand contact above ground, not at the shelf."""
from grip12 import *
from scipy.fft import idct
from scipy.interpolate import CubicSpline
FIELDS=('lean','lower','trail','hand','distance','extend','bend','spread','hip','side','carryH','carryD','carryTilt','knee')
N_PHASE=75
N_MODE=12
AHEAD=.738
SETTLE=1.412
def field_basis(height,load):
    h=np.clip(height,.172,1.276)
    u=2.*load-1.
    lo=ease(.758-h,.0,.542)
    x=(h-.706)/.55
    # Height drives a nonlinear transition from squatting to a waist lift,
    # with an additional effect of load near the floor and near the chest.
    return np.array([1.,x,lo*.96,.69*x*x,.41*u,.47*u*lo,.33*u*x,.27*np.cos(x*PI)])
@lru_cache(maxsize=1)
def read_lift():
    with np.load(model_folder()/'I3/lift.npz',allow_pickle=False)as q:
        return q['coef'].astype(float)
def lift_motion(t,height,load,coef=None):
    b=read_lift()if coef is None else coef
    v=np.tensordot(field_basis(height,load),b,axes=(0,0))
    x=idct(v,n=N_PHASE,type=2,norm='ortho',axis=0)
    ts=np.linspace(-AHEAD,SETTLE,N_PHASE)
    q=CubicSpline(ts,x,axis=0)
    at=q(.0)
    v=q(np.clip(t,-AHEAD,SETTLE))
    end=q(SETTLE)
    out=SimpleNamespace(**{k:v[:,i]for i,k in enumerate(FIELDS)})
    out.touch=SimpleNamespace(**dict(zip(FIELDS,at)))
    out.end=SimpleNamespace(**dict(zip(FIELDS,end)))
    return out
