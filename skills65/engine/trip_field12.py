"""S5 | task response to a misstep in locomotion. Low order temporal
fields stored in heading-local axes, evaluated on the live gait phase."""
from recover_field12 import *
TRIP_NAMES=['base_pitch','max_pitch','lateral','extension','dip','when','length']
def task_vector(speed,drive):
    v=np.clip((speed-2.)/2.,-.54,1.29)
    d=2.*drive-1.
    return np.array([1.,d,v,d*v])
@lru_cache(1)
def response_data():
    with np.load(model_folder()/'S5/misstep.npz',allow_pickle=False)as d:return dict(d)
def misstep_query(speed,drive,u,style=None):
    m=response_data()
    feature=task_vector(speed,drive)
    weights=np.tensordot(feature,m['B'],axes=1)
    if style is not None:weights+=np.tensordot(style,m['modes'],axes=1)
    return phase_terms(u,len(weights))@weights,dict(zip(TRIP_NAMES,feature@m['features']))

