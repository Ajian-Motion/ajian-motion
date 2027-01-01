from lateral_reach13 import move_along
from objects12 import object_tracks
def solve_preset(mode,cfg):
    if mode!='SideCatch':raise ValueError('Expected SideCatch')
    x,a=move_along(cfg,True)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
