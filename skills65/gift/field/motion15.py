"""Offline controllers for two conditioned neural motion families."""
from __future__ import annotations
from dataclasses import asdict, replace
import numpy as np
import ride
import flow15
import geometry
from cycling_tasks import journey

HZ = 60
FRAMES = {'city':ride.CITY, 'trail':ride.TRAIL, 'drop':ride.DROP}
STROKES = ('crawl', 'breast', 'submerge', 'tread', 'side')
ACTIONS = ('pedal','route','voyage', *STROKES)


def number(x,lo,hi,label):
    if isinstance(x,bool) or not isinstance(x,(int,float)) or not lo <= x <= hi:
        raise ValueError(f'{label} must be in [{lo}, {hi}]')
    return float(x)


def bike_task(action, inputs):
    opts = dict(inputs)
    frame = opts.pop('frame','trail')
    if frame not in FRAMES:
        raise ValueError('Choose city, trail or drop')
    if action == 'route':
        seconds = number(opts.pop('seconds',11.8),7.8,16.,'seconds')
        turn = number(opts.pop('turn',1.),-1.5,1.5,'turn')
        side = opts.pop('side',1)
        if side not in (-1,1):
            raise ValueError('side must be +1 or -1')
        cmd = journey(seconds,FRAMES[frame],turn,side)
        events = [[label,round(t*seconds/11.8,5)]for label,t in [
            ('Seated',.4), ('Stand',2.32), ('Accelerate',3.67), ('Ease off',5.47),
            ('Set pedals',6.17), ('Brake',7.36), ('Sit',8.96), ('Pedal again',10.30)]]
    else:
        sec=number(opts.pop('seconds',4.5),.5,30.,'seconds')
        rpm=number(opts.pop('rpm',78.),0.,119.,'rpm')
        effort=number(opts.pop('stand',0.),0.,1.,'stand')
        speed=number(opts.pop('speed',max(.90,.053*rpm)),.5,8.,'speed')
        turn=number(opts.pop('turn',0.),-20.,20.,'turn')
        grade=number(opts.pop('grade',0.),-.12,.12,'grade')
        tuck=number(opts.pop('compact',.55),0.,1.,'compact')
        phase=number(opts.pop('phase',0.),-2*np.pi,2*np.pi,'phase')
        cmd=ride.Ride(sec,rpm,effort,FRAMES[frame],speed,grade=grade,
                      direction_rate=turn,compact=tuck,phase=phase)
        events=[['Pedal' if rpm else 'Coast',0.]]
    if opts:
        raise ValueError('Unused options '+', '.join(sorted(opts)))
    return cmd,events


def pool_task(action, inputs):
    opts = dict(inputs)
    mirror = opts.pop('mirror',False)
    if type(mirror) is not bool:
        raise ValueError('mirror requires true or false')
    if action=='voyage':
        defaults = asdict(flow15.Trip())
        unknown = set(opts)-set(defaults)
        if unknown:
            raise ValueError('Unused options '+', '.join(sorted(unknown)))
        for k in ('approach','depart','underwater'):
            if k in opts and (type(opts[k]) is not int or not 1<=opts[k]<=6):
                raise ValueError(k+' must be a stroke count from 1 to 6')
        for k,limits in [('phase',(-1,1)),('yaw',(-100,100)),('start',(-360,360)),('water',(1.5,3.))]:
            if k in opts:
                number(opts[k],*limits,k)
        req=flow15.Trip(**opts,mirror=mirror)
        ctl=flow15.controls(req)
        if ctl.t[-1]>30.:
            raise ValueError('Fewer strokes or a faster tempo needed for the 30s viewer limit')
        labels=['Scull','Start','Advance','Dive','Underwater','Rise','Surface','Stop','Tread']
        events=[[k,round(float(t),5)] for k,t in zip(labels,ctl.knots)]
        return flow15.generate(req),events
    sec=number(opts.pop('seconds',5.),.5,30.,'seconds')
    base=flow15.recipe(action)
    limits={'tempo':(.77*base.tempo,1.24*base.tempo),'turn':(-23.,23.),
            'speed':(.0,2.18),'phase':(-1.,1.),'reach':(.18,1.),'face_down':(-.14,.91)}
    for k,lim in limits.items():
        if k in opts:
            opts[k]=number(opts[k],*lim,k)
    if 'turn' in opts:
        opts['rate_of_turn']=opts.pop('turn')
    for k in ('kicks','breathe_every'):
        if k in opts and (action!='crawl' or type(opts[k]) is not int or not 1<=opts[k]<=(3 if k=='kicks' else 6)):
            raise ValueError(k+' must be a supported crawl count')
    if action=='tread' and opts.get('speed',0.0)>.08:
        raise ValueError('Treading water has no forward propulsion')
    unknown = set(opts)-{'tempo','rate_of_turn','speed','phase','reach','face_down','kicks','breathe_every'}
    if unknown:
        raise ValueError('Unused options '+', '.join(sorted(unknown)))
    return flow15.swim(replace(base,mirror=mirror,**opts),sec),[[action.capitalize(),0.]]


def build(action,options=None,scene=True):
    if action not in ACTIONS:
        raise ValueError('Unknown movement')
    opts = dict(options or {})
    if action in ('route','pedal'):
        cmd,events=bike_task(action,opts)
        take=ride.generate(cmd)
        props=geometry.bicycle(take) if scene else {}
        group='pedalling'
    else:
        take,events=pool_task(action,opts)
        props=geometry.water(take) if scene else {}
        group='aquatics'
    x=take.x
    if x.ndim!=2 or x.shape[1]!=207 or not np.isfinite(x).all():
        raise ValueError('Expected a finite 51-joint motion')
    q=x[:,3:].reshape(len(x),51,4)
    if np.max(abs(np.linalg.norm(q,axis=2)-1))>1.e-5 or np.min((q[1:]*q[:-1]).sum(axis=-1)) < -1.e-7:
        raise ValueError('Inconsistent rotations')
    return dict(duration=(len(x)-1)/HZ,poses=x.round(6).tolist(),controller=group,
                preset=action,settings=opts,events=events,props=props)
