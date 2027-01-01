"""12.8. Load, route, serve and walk away using the same support clock."""
from frame_freight13 import complete
from serve_clear13 import pass_with
from bench_angle13 import leave_space
from carry_room13 import furnish
from objects12 import object_tracks
from corner_carry13 import around,fixture,with_table
from haul_clock13 import Freight
from carry_detour13 import round_trip
def tray_lift(a):pass_with(a,.124,.354,True)
def departing(a,angle,route):return leave_space(a,angle,route,107.,.064,.938,16.)
def porter(cfg,weights=None,recovery=None):
    params=dict(cfg)
    service=params.pop('carrier','parcel')
    room=params.pop('room','simple')
    table=params.pop('round_table',False)
    fixed=params.pop('table',[])
    steer=params.pop('steer',True)
    gap=params.pop('gap',.086)
    fixed_end=params.pop('keep_end',False)
    if service not in ('tea','parcel','fruit'):raise ValueError('carrier: tea, parcel or fruit')
    params['kind']='tray'if service=='tea'else 'box'
    def solve(q):return complete(q,True,weights,recovery,service=tray_lift,egress=departing)
    q=Freight(**params)
    if fixed and steer and fixed_end:x,a=round_trip(q,solve,fixed,gap)
    elif fixed:x,a=around(q,solve,fixed,gap,steer)
    else:x,a=solve(q)
    furnish(a,service,room,table and not fixed)
    if fixed:with_table(a,fixture(fixed))
    return x,a
def solve_preset(mode,cfg):
    if mode!='Freight':raise ValueError('unknown load mode')
    x,a=porter(cfg)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
