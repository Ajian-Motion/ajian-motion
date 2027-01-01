"""Empirical banking on a curved path. All input headings are continuous."""
from phase12 import *
@lru_cache(1)
def params():
    with np.load(model_folder()/'M4/corner.npz')as f:return dict(f)
def describe(t,h,v):
    # Use both acceleration and signed curvature. Capped functions keep rare
    # combinations of sprint speed and a very sharp corner from extrapolating.
    theta=smooth(h,.076/(t[1]-t[0]))
    history=theta-np.interp(t-.355,t,theta)
    preview=np.interp(t+.34,t,theta)-theta
    rate=np.gradient(theta,t)
    line=rate*v
    q=v-2.43
    return np.stack([line*.22,rate*.4,history,preview,np.tanh(line*.28),np.tanh(rate*.55),
        np.tanh(q*.85)*history,np.tanh(q*.85)*preview],axis=1)
def response(a):
    h=a.h;t=a.t
    weights=params()['coeff']
    vec=describe(t,h,a.v)
    targets=(vec@weights)
    offset,lean,roll,gaze=smooth(targets,.067*a.p.hz).T
    speed=a.v
    load=a.runs*ease(speed,1.35,2.34)
    w=np.gradient(h,a.t)
    lateral=w*speed
    # Small finite tilt acts over the whole step, including the air phase.
    wanted=load*np.tanh(offset/.124)*.124
    a.outside=wanted
    rest=a.extra_side
    # Both offsets and lean were measured relative to angular trajectory,
    # not the arms. Blend away from the learned mean in unsupported regions.
    demand=.61*np.tanh(lean/.223)*.223+.39*rest
    a.extra_side=mix(rest,demand,load)
    a.extra_roll=mix(a.extra_roll,-.50*a.extra_side,load)
    a.tilt_corr=mix(a.tilt_corr,.47*.212*np.tanh(roll/.212)-.57*a.extra_side,load)
    sight=a.shift(h,.215)-h
    a.gaze_lead=mix(a.gaze_lead,np.tanh((.25*gaze+.46*sight+.29*a.gaze_lead)/.604)*.604,load)
    a.bank_signal=targets
    bank_balance(a)
def modify_support(a,origin,contact):
    h0=a.at(a.h,origin+contact)
    x=a.at(a.outside,origin+contact)
    return mv(ry(h0),V(-x,0,0))


@lru_cache(1)
def bank_model():
    with np.load(model_folder()/'M4/curve-load.npz')as q:return dict(q)
def bank_balance(a):
    # A running turn is driven by the angular acceleration of the path,
    # as well as the head/shoulder anticipation already computed in M3.
    t=a.t;v=a.v;h=a.h;hz=a.p.hz
    w=a.runs*ease(v,1.45,2.23)*getattr(a.p,'bank',1.)
    if max(w)<.01:return
    rate=np.gradient(smooth(h,.128*hz),t)
    incoming=(h-a.shift(h,-.19))/.19
    outgoing=(a.shift(h,.19)-h)/.19
    # Smooth across stance and choose the next load direction a fraction
    # of a step ahead; a reversal never toggles the bank sign in one frame.
    future=.061
    steer=.82*rate+.18*(a.shift(rate,.12))
    theta=np.arctan2(v*steer,9.81)
    theta=limit(theta,-.509,.509,.062)
    vec=np.column_stack([theta,theta*(np.clip(v,.75,5.2)-3.23)*.57,theta*(abs(steer)-1.),(outgoing-incoming)*.18])
    pred=smooth(vec@bank_model()['beta'],.068*hz)
    lean,overall,leg,waist,roll,neck,eye=pred.T
    # The measured foot line includes both a planted and a flexed leg.
    # Transfer the implied load without prescribing a target shoe rotation.
    step=limit(np.sin(leg)*.635,-.301,.301,.023)
    a.outside=mix(a.outside,step,.84*w)
    a.extra_side=mix(a.extra_side,lean,.917*w)
    a.extra_roll=mix(a.extra_roll,waist,.855*w)
    a.tilt_corr=mix(a.tilt_corr,roll,.78*w)
    a.applied_bank=w*overall
    a.arm_bank=.655*w*lean
    a.eyes=a.eyes+.014*abs(overall)*w
    # Retain the prior gaze control. Its speed-specific refit had worse
    # validation error than looking straight ahead in some curved tasks.

