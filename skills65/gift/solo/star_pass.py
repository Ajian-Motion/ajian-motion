"""Reproduce the shelf, turning-run and cart settings from the studio."""
from assembly import Stage
from control import Actor
from locomotion import journey
import numpy as np


def lane():
    from blocks12 import ledges,box
    sc=ledges([],[0.],-9.,17.,width=8.,edges=False,name='直线折返')
    sc['blocks'][0]['rgb']=[.77,.816,.789]
    for side in (-1,1):
        at=.28+side*1.168
        sc['blocks'].append(box([at,.001,4],[.033,.0018,26],[.966,.975,.926]))
        for j in range(-16,35):
            w=.147 if j%2==0 else .071
            sc['blocks'].append(box([at+side*(.015+.5*w),.001,j*.5],[w,.0016,.016],[.48,.623,.594]))
    for z in (0,7.98):
        sc['blocks'].append(box([.28,.001,z],[2.328,.0015,.049],[.21,.529,.488]))
    return sc


def shuttle(options):
    from follow_reverse13 import resume_run,Continue
    soften=options.pop('soften')
    if not .0 <= soften <= 1.:raise ValueError('soften must be in 0..1')
    x,m=resume_run(options,True,controls=Continue(soften=soften))
    start=182
    if len(x)<=start:raise ValueError('Not enough room for the return')
    k=start+np.argmin(abs(x[start:,2]))
    return Stage('Return',Actor(x[:k+1]),scene=lane()).labels(*m.events)


def shopping():
    from pressure_walk import roll
    from furniture import tiled
    from props1k import cart_parts,draw_wheels
    route=journey([[-1.01,-3.474],[-1.01,-1.963],[-.755,-.87],[.212,.193],[1.284,.743],[2.733,1.114]],
                  speed=1.119,initial=0.,final=78.,wait=.87,settle=.91,arm=.71,stance=.198,seed=1206)
    r=roll(route)
    scene=Stage('推购物车',Actor(r.body),scene=tiled('门店',-5.,3.76,width=11.))
    scene.add('购物车',r.handle,cart_parts())
    draw_wheels(scene,r.handle,[[s*.188,.056,z]for z in [.208,.588]for s in (-1,1)],.056,width=.03,prefix='脚轮')
    m=r.request.marks
    scene.labels(('搭上推杆',m['move']-.139),('发力',m['move']),('预看弯道',m['point1']),
        ('进入弯道',m['point2']),('推过弯心',m['point3']),('带住车',m['settle']-.26),('停稳',m['settle']+.23))
    return scene


def beamway():
    from shoulder_carry import arrange,Carry
    from props1k import beam
    info=journey([[-.68,-2.62],[-.68,-1.04],[-.29,.61],[.79,2.08]],speed=1.19,seed=349,
                 arm=.924,wait=.344,settle=.58)
    load=Carry(kind='beam',model='enriched',seat=True,curve=.206,column=.826)
    return beam(arrange(info.body,theta=np.deg2rad(info.bearing),speed=info.speed,load=load))
