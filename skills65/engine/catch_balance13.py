"""Carry a disturbance into a deliberate stop on the same supporting feet."""
from misstep12 import Misstep,setup_trip,torso_trip,legs_trip,arms_trip,misstep
from settle_walk13 import end_course
from action12 import mirror
from kin12 import *
from dataclasses import dataclass
@dataclass
class RecoverStop(Misstep):
    finish:str='stand'
    support:float=1.
    pace:float=1.
    space:float=1.
    def validate(self):
        self.closed()
        if self.finish not in ('stand','continue'):raise ValueError('Choose stand or continue')
        if not .0<=self.support<=1.:raise ValueError('Support should be in [0, 1]')
        if not .77<=self.pace<=1.32 or not .85<=self.space<=1.23:raise ValueError('Invalid response range')
        if self.finish=='stand':
            if self.after_speed:raise ValueError('Specify no residual speed to stand still')
            if abs(self.turn)>35.:raise ValueError('For a large redirection, turn after finding balance')
        return self
def first(a,coef):
    p=a.p;t=a.t
    r=a.q
    # Prioritize the first saving step. The foot that catches the load
    # is chosen from the ongoing walk/run phase.
    driver=ease(p.speed,1.7,3.65)
    stress=np.clip(.371+.461*p.force+.247*abs(p.drift)/.382,.0,1.)
    step=.194+.067*driver+.069*p.force+.027*stress
    moment=a.peak+p.pace*step+.106*driver
    h=r.h
    target=(-1 if p.right else 1)*p.turn*RAD
    change=smoother(t,a.peak*.31,moment+.086)
    h=mix(h,target,change)
    lateral=abs(np.median(h[(t>-.02)&(t<moment)])-target)
    load=end_course(p,t,r.phase,r.rate,h,moment,speed=p.speed,origin=np.zeros(3),
         side=min(1.,lateral/.873+.46*abs(p.drift)),loss=stress,weight=p.support,net=coef)
    a.nominal=r;a.q=load;a.focus=moment;a.catch=load.anchor
def balance_stop(settings,debug=False,net=None):
    p=RecoverStop(**settings)if isinstance(settings,dict)else settings
    p.validate()
    if p.finish=='continue':
        x,a=misstep(p,True)
        a.events=[['失衡',float(a.onset)],['补步',float(a.onset+a.peak)],['恢复前行',float(a.onset+a.end)]]
        return (x,a)if debug else x
    a=setup_trip(p)
    first(a,net)
    torso_trip(a);legs_trip(a);arms_trip(a)
    x=fixq(from_world(a.root,a.r))
    if p.right:x=mirror(x)
    a.relative=a.t.copy()
    a.onset=-a.t[0];a.t=a.t+a.onset
    a.scene=None
    s=a.q.ctrl.stops[0]
    pressure=float(a.catch+a.onset)
    rear=float(a.q.ctrl.event_time(.92))
    a.events=[['失衡',float(a.onset)],['调整重心',float(a.onset+a.peak*.7)],
       ['前脚接重',pressure],['后脚收稳',rear],
       ['恢复站立',min(float(a.t[-1]),float(a.onset+a.end))]]
    assert np.isfinite(x).all()
    return (x,a)if debug else x
