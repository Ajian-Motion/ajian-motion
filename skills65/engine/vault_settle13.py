"""A hand-supported crossing whose first landing decides the final stopping steps."""
from rail_exit13 import *
from settle_walk13 import end_course
from flight_program13 import take
from hip_recover13 import recover
from free_knees13 import guard
from dataclasses import asdict
from types import SimpleNamespace as NS
@dataclass
class VaultStop(Fly):
    finish:str='stand'
    support:float=1.
    pace:float=1.
    space:float=1.
    def validate(self):
        super().validate()
        if self.finish not in ('continue','stand'):raise ValueError('Choose a supported exit')
        if self.finish=='stand'and self.exit_speed:raise ValueError('Standing requires zero residual speed')
        if self.finish=='stand'and abs(self.departure)>35.:raise ValueError('For a larger turn, steady the feet before turning')
        if not .0<=self.support<=1. or not .67<=self.pace<=1.49 or not .85<=self.space<=1.19:raise ValueError('Invalid recovery control')
        return self
def plan_exit(a,q,net,method=0):
    # Continue from the synthesized flight, accounting for residual speed
    # before setting either of the two landing feet on the floor.
    approach=a.stream
    v=a.catchV
    h=a.hz;t=a.t-a.d
    fast=ease(v,2.07,4.164)
    bind=None
    if method==0:
        focus=q.pace*(.413+.167*fast+.054*q.drop)
    elif method==1:
        focus=q.pace*(.285+.083*fast+.056*q.drop)
    elif method==2:
        focus=q.pace*(.547+.139*fast)
    elif method>=3:
        subsequent=method-3
        if method>=6:
            # Return from the first landing on whichever foot follows.
            # A faster flight can spend its momentum on extra short steps.
            impulse=v+.473*q.drop+.172*(q.pace-1.)
            threshold=3.36 if method==7 else 3.711
            subsequent=0 if impulse<2.541 else 1 if impulse<threshold else 2
        adjust=1.+.266*(q.pace-1.)
        interval=(.381-.074*fast)*adjust
        plant=a.lag+(.091-.023*fast)*adjust if not subsequent else a.lag+interval*(subsequent-.124)
        if subsequent==0:
            focus=(.278+.021*(v-2.16)+.039*q.drop)*adjust
        else:
            focus=plant+.028-.105*fast**1.3
        focus=min(focus,t[-1]-.661)
        bind=NS(touch=a.landing+a.lag if hasattr(a,'landing') else a.t[a.j]-a.t[0]+a.lag,
            plant=plant+a.t[a.j]-a.t[0],steps=subsequent)
    else:raise ValueError('Unknown timing study')
    focus=min(focus,t[-1]-.715)
    power=np.clip(.612+.13*fast+q.drop*.875,.0,1.)
    rates=t*.0+v
    target=q.departure*RAD*a.flip
    turn=target*smoother(t,-.089,focus+.119)
    start=np.array([.0,.0,a.travel])
    a.source_phase=approach.phi
    a.stream=end_course(q,t,approach.phi,rates,turn,focus,speed=v,origin=start,base_at=.0,
       side=abs(q.departure)/46.,air=power,weight=q.support,net=net,binding=bind)
    a.halt=focus;a.lead=a.stream.anchor
def build_stop(q,net=None,method=0):
    a=schedule(q)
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
    plan_exit(a,q,net,method)
    response(a)
    a.root[:,1]+=a.remaining
    finish_legs(a)
    a.root[:,1]-=q.drop
    a.l.root[:,1]-=q.drop
    hands(a)
    x,a=end_rail(a,q,True)
    x=guard(recover(x,a),a)
    a.scene=floor_scene(a,q,x)
    tag=['单手借力','双手借力','侧身过墙'][a.idx]
    stop=a.stream.ctrl
    second=float(stop.event_time(.938))
    a.events=[['离地',float(a.onset)],[tag,float(a.onset+[.472,.298,.389][a.idx]*a.d)],
           ['第一脚落地',float(a.landing)],['另一脚落地',float(a.second)],
           ['消化前冲',float(a.landing+a.halt)],['站稳',min(float(a.t[-1]),second+.145)]]
    return x,a
def land_steady(settings,debug=False,net=None,method=0):
    q=VaultStop(**settings)if isinstance(settings,dict)else settings
    q.validate()
    if q.finish=='continue':
        args={k:v for k,v in asdict(q).items()if k in asdict(Fly())}
        x,a,labels=take('Rail',args);a.events=labels
    else:x,a=build_stop(q,net,method)
    return (x,a)if debug else x
