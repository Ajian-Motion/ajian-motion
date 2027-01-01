from reroute_item13 import redirected
from objects12 import object_tracks
def solve_preset(mode,cfg):
    if mode!='ErrandPlus':raise ValueError('expected ErrandPlus')
    x,a=redirected(cfg,True)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
