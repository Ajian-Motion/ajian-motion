from shelf_landing13 import pickup
from objects12 import object_tracks
def solve_preset(mode,cfg):
    if mode!='ShelfLanding':raise ValueError('Expected ShelfLanding')
    x,a=pickup(cfg,True)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
