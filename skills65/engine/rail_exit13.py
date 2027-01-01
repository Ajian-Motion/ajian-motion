"""S8 | Independent task planning for support and runout through AC02.
The drive, striding leg, height, breadth and floor determine the timing.
"""
from rail13 import *
from railline13 import pressure_path,set_clearance,seat_angle
from launch_rail13 import distance_to_edge
from lower_rail13 import ledge_clock,floor_scene
from flight_drive13 import in_launch,out_launch

@dataclass
class Fly(Rail):
    drive:float=-1.
    def validate(self):
        self.closed()
        if self.drive!=-1. and not .0<=self.drive<=1.:raise ValueError('Drive is automatic (-1) or within [0,1]')
        if not .0<=self.drop<=.48:raise ValueError('The outgoing surface must be at most 48 cm lower')
        return self

def vault_run(config,debug=False):
    q=Fly(**config)if isinstance(config,dict)else Fly(**vars(config))if type(config)is Rail else config
    a=schedule(q.validate())
    distance_to_edge(a)
    set_clearance(a)
    in_launch(a,q)
    curve_root(a)
    prepare_pose(a)
    seat_angle(a)
    pressure_path(a,1.09,.461)
    solve_clearance(a)
    ledge_clock(a,q.drop)
    catch_clock(a)
    out_launch(a,q)
    response(a)
    a.root[:,1]+=a.remaining
    finish_legs(a)
    a.root[:,1]-=q.drop
    a.l.root[:,1]-=q.drop
    hands(a)
    x,a=end_rail(a,q,True)
    a.scene=floor_scene(a,q,x)
    return (x,a)if debug else x
