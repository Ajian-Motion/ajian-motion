"""Task-conditioned fields for changing level. The same functions
are used to query rises, descents and changes while travelling."""
from recover_field12 import *
LOW_FIELDS=('progress','fore','side','pelvis','roll','turn','chest','gaze','look','upper','lower','floor','thigh','shank','bend',
            'leftUx','leftUy','leftUz','leftFx','leftFy','leftFz','rightUx','rightUy','rightUz','rightFx','rightFy','rightFz')
def lower_vector(kind,up,y,span,extend=.0,pace=.0):
    knee=float(kind=='knee');move=float(kind=='moving')
    z=1. if up else -1.
    h=np.clip((.452-y)/.179,-1.4,1.37)
    v=np.clip((.523-span)/.29,-1.6,1.35)
    a=float(extend)
    speed=np.clip(pace/2.-.7,-.7,1.41)*move
    return np.array([1.,z,h,v,a,knee,move,z*knee,z*move,v*knee,v*move,a*knee,h*knee,h*move,a*z,h*z,v*z,speed])
def lower_clocks(sec,duration):
    return np.clip((np.asarray(sec)/duration+.514)/2.064,.0,1.)
@lru_cache(1)
def low_model():
    with np.load(model_folder()/'S6/transfer.npz',allow_pickle=False)as f:return dict(f)
def lower_query(kind,up,level,duration,u,extend=0.,pace=.0,latent=None):
    m=low_model();v=lower_vector(kind,up,level,duration,extend,pace)
    z=np.tensordot(v,m['curve'],axes=1)
    if latent is not None:z+=np.tensordot(latent,m['modes'],axes=1)
    y=phase_terms(u,len(z))@z
    return dict(zip(LOW_FIELDS,y.T))

