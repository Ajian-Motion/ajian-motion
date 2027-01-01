"""Population profiles of a seated support exchange. No clip identifiers."""
from recover_field12 import *
CHAIR_SIGNALS=('level','advance','lateral','tilt','hips','lean','back','shoulder','gaze','pitch','yaw','heading','ankle','knee','width','elbow','upper','fore','palmY','palmZ','palmX','heel','stance','balance')
def chair_inputs(up,pace,depth,width,direction,lean=.0):
    s=1. if up else -1.
    v=float(np.clip((pace-.565)/.283,-1.,1.5))
    d=float(np.clip((depth-.358)/.12,-1.1,1.18))
    w=float(np.clip((width-.212)/.16,-1.03,1.39))
    a=float(np.clip(abs(direction)/RAD/92.,0.,1.33))
    l=float(np.clip(lean/.38,-1.,1.04))
    return np.array([1.,s,v,d,w,a,l,s*v,s*d,s*a,d*v,a*v,s*l,a*l])
@lru_cache(1)
def chair_field():
    with np.load(model_folder()/'I5/seat.npz',allow_pickle=False)as v:return dict(v)
def chair_response(u,up,pace,depth,width,direction,lean=.0,variation=None):
    m=chair_field()
    b=np.tensordot(chair_inputs(up,pace,depth,width,direction,lean),m['wave'],axes=1)
    if variation is not None:b+=np.tensordot(variation,m['modes'],axes=1)
    q=phase_terms(.5+u/3.4,len(b))@b
    return dict(zip(CHAIR_SIGNALS,q.T))

@lru_cache(1)
def offset_beta():
    with np.load(model_folder()/'I5/seat_support.npz',allow_pickle=False)as m:return m['beta']
def features(h,depth,width,stagger,pitch):
    y=(np.asarray(h)-.461)/.10
    d=(np.asarray(depth)-.355)*10
    w=(np.asarray(width)-.237)*13
    s=(np.asarray(stagger)-.064)*13
    m=(np.asarray(pitch)+.275)*5.
    return np.stack(np.broadcast_arrays(1.,y,d,w,s,m,y*y,y*m,w*y,d*y,y*d*d,d*m,y**3),axis=-1)

def seat_front(height):
    return .207-.141*np.clip((height-.46)/.082,.0,1.)
def support_height(height,depth,width,stagger,pitch):
    basis=features(height,depth,width,stagger,pitch)
    return np.clip(basis@offset_beta(),.065,.11)

