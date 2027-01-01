"""S7. A compact time field for arriving near an object, looking out
and returning. Height and observation side are supplied by the task."""
from recover_field12 import *
@lru_cache(1)
def cover_fit():
    with np.load(model_folder()/'S7/response.npz',allow_pickle=False)as file:return dict(file)
def look_query(height,up,back):
    y=float(np.clip((height-.551)/.31,-1.247,1.051))
    u=int(up);v=int(back)
    return np.asarray([1.,y,u,v,u*v,u*y,v*y],float)
def arrival_query(v,level,turn):
    v=np.clip((v-3.844)/1.54,-1.31,1.26)
    y=np.clip((level-.6)/.24,-1.159,1.26)
    h=np.clip(abs(turn)/1.619,0.,1.285)
    return np.array([1.,v,y,h,v*y,v*h,y*h])
def cover_query(phase,coeff,label):
    z=cover_fit()
    temporal=np.tensordot(coeff,z[label],axes=1)
    return phase_terms(phase,len(temporal))@temporal,dict(zip(z[label+'_keys'].tolist(),coeff@z[label+'_params']))

