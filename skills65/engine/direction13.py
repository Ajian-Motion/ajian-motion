"""Reusable M9 phase controller for a single high-deceleration change of direction.
Infer the foot from speed, turn and support likelihood; when a caller needs a
specific pivot, use that foot or explain that a sweep cannot hold a full stop.
"""
from swing_guard13 import *
from dataclasses import fields

def foot_choice(q,model):
    opts=turn_parameters(q,model)
    if q.side!='auto':
        if q.side=='in' and (abs(q.degrees)>136. or q.pause>.0):
            raise ValueError('Inside sweep requires an uninterrupted exit through 54–136 degrees')
        return q.side
    if q.pause>.0 or abs(q.degrees)>=131.:return 'out'
    w=opts.y['support'][0]
    prior=.51+.082*ease(opts.v,2.92,3.53)
    bias=.095*ease(abs(q.degrees),109.,132.)+.14*ease(abs(q.speed-q.exit),1.39,2.74)
    return 'in' if w+bias<prior and min(q.speed,q.exit)>1.513 else 'out'
def calibration(q,side):
    if side=='in':
        return Passage(side='in',brake=.667,catch=.019,force_forward=.148,outer_recovery=.481,
            angle_prep=.278,sweep=.704,separation=.171,turn_load=1.103,foot_at=.194)
    return Passage(side='out',angle_prep=.424,sweep=.865,separation=.157)
def change_direction(params=None,debug=False,*,model=None):
    q=Redirect(**params) if isinstance(params,dict) else params or Redirect()
    if model is None:model=learned()
    side=foot_choice(q,model)
    b=calibration(q,side)
    return bend_and_go(q,debug,model=model,adjust=b)
