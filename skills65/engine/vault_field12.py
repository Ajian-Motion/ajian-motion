"""Contact-phase response model in the traversal frame. Numerical model is
deliberately restricted to low-order group coefficients, not source clips."""
from action12 import *
CORE=[1,2,3,4,5,6,7,8,9,32,33,34,35,69,70,71,72,83,84,85,86]
def pulse(u,n):
    f=np.clip((u+.48)/1.96,.0,1.)
    return np.cos(np.pi*f[...,None]*np.arange(n))
def near_rotation(x):
    h,s,g=np.linalg.svd(x)
    b=h@g;neg=np.linalg.det(b)<0
    if neg.any():
        h[...,2]*=np.where(neg,-1.,1.)[...,None]
        b=h@g
    return b
def features_vault(mode,velocity):
    mark=np.asarray(mode)[...,None]==np.array(['single','double','seat'])
    b=mark.astype(float)
    center=np.array([4.69,2.689,2.165])
    v=np.clip((np.asarray(velocity)[...,None]-center)/1.48,-1.,1.)
    return np.concatenate([b,b*v],axis=-1)
@lru_cache(1)
def vault_data():
    with np.load(model_folder()/'S3/support.npz',allow_pickle=False)as z:return dict(z)
def query_vault(u,mode,speed,styles=None):
    m=vault_data()
    features=features_vault(mode,speed)
    phase=np.tensordot(features,m['B'],axes=1)
    if styles is not None:
        phase=phase+np.tensordot(styles,m['variation'],axes=1)
    x=pulse(u,len(phase))@phase
    return x[:,:3],dict(zip(CORE,np.moveaxis(near_rotation(x[:,3:].reshape(len(x),-1,3,3)),1,0)))

