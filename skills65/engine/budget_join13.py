"""S10 route-constrained handover. Contact and speed take priority;
avoid moving a whole obstacle just to line up the foot cycles.
"""
from route_space13 import *

def estimate_booking(c):
    # A path-centred error over the landing, running and the next takeoff.
    x=c.stride.copy()
    ri=c.a.dist[c.i]-np.interp(c.a.end,c.a.t,c.a.dist)
    rb=np.interp(c.b.begin,c.b.t,c.b.dist)-c.b.dist[c.j]
    delta=c.shift+mv(ry(c.yaw),c.b.x[c.j,:3])-c.a.x[c.i,:3]
    x+=dot(delta,unit(horizontal(c.a.v[c.i]+mv(ry(c.yaw),c.b.v[c.j]))))
    tA=c.a.t[c.i]-c.a.end
    tB=c.b.begin-c.b.t[c.j]
    usable=ri*(1.-.269/tA)+rb*(1.-(.493 if c.b.kind=='Shelter' else .29)/tB)
    rel=(x-c.goal)/np.maximum(usable,.717)
    return NS(dist=x,strain=rel)

def booked(bank0,stiff=.78,phase=1.,contact=1.,name='booked'):
    for lib in bank0.library:
        for row in lib:
            for c in row:
                fit=estimate_booking(c)
                pressure=abs(fit.strain)
                difference=c.plans['coupled']-.84*c.phase-c.diff
                score=(phase*.84*c.phase+contact*c.diff+difference+
                       stiff*(.684*pressure+10.1*np.maximum(.0,pressure-.077)**2+2.7*np.maximum(.0,pressure-.141)))
                c.plans[name]=score
    return bank0
def arrange(q,engine=None,bank=None,stiff=.78):
    if isinstance(q,dict):q=Line(**q)
    bank=bank or choices(q,engine)
    if q.strategy!='coupled':
        return decide(bank,q.strategy)
    made=booked(bank,stiff)
    return decide(made,'booked')
def assemble_plan(q,engine=None,bank=None):
    s=arrange(q,engine,bank)
    if s.policy=='booked':
        x,a=conform(s)
    else:
        x,a=synthesize(s)
    return x,a
