from table_reach13 import exchange
from objects12 import object_tracks
def solve_preset(kind,inputs):
    if kind!='TableReach':raise ValueError('Expected TableReach')
    x,a=exchange(inputs,True)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
