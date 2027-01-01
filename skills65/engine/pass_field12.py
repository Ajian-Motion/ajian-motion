"""Collect on the move. Learn concurrent shoulder and trunk responses,
conditioned on the limb, pace, body support and task geometry. The T
pickup-layer statistics are separate from this locomotor prior."""
from recover_field12 import *
def pass_terms(speed,pitch,abduction,foot,x,y,z):
    sp=np.clip((speed-2.15)/1.72,-1.04,1.48)
    th=np.clip(pitch/.531,-1.32,1.26)
    open0=np.clip((abduction-.035)/.122,-1.33,1.4)
    stagger=np.clip(foot/.359,-1.44,1.39)
    outward=np.clip((x-.324)/.137,-1.12,1.48)
    high=np.clip((y-.019)/.193,-1.307,1.42)
    lead=np.clip(z/.248,-1.34,1.47)
    return np.stack(np.broadcast_arrays(1.,sp,th,open0,stagger,sp*th,sp*stagger,
        outward,high,lead,outward*high,high*lead,lead*th,sp*outward,sp*high,lead*stagger),axis=-1)
PASS_AXES=['incline','lean','chest','twist','raise','gaze','freeX','freeY','freeZ','foreLift','freeFlex','elbow','width','front','height']
@lru_cache(1)
def pass_model():
    with np.load(model_folder()/'I2/response.npz',allow_pickle=False) as d:return dict(d)
def response_curve(dt,speed,pitch,abd,step,x,y,z):
    m=pass_model()
    co=pass_terms(speed,pitch,abd,step,x,y,z)
    value=np.tensordot(co,m['weights'],axes=1)
    baseline=np.tensordot(co[:7],m['base'],axes=1)
    result=phase_terms(.5+dt/.6,value.shape[0])@value
    rest=phase_terms(.5+dt/.6,baseline.shape[0])@baseline
    return dict(zip(PASS_AXES,result.T)),dict(zip(PASS_AXES,(result-rest).T))
