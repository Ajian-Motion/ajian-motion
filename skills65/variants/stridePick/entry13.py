from arm_path13 import take_in_stride
from objects12 import object_tracks
def solve_preset(mode,cfg):
    if mode!='ReachPass':raise ValueError('Expected ReachPass')
    x,a=take_in_stride(cfg,True)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
