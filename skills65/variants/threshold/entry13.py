"""Parameterized gate and low shelf controllers for the preset runner."""
from hinge_push13 import swing_press
from sight_draw13 import careful_pull
from objects12 import object_tracks
def solve_preset(mode,cfg):
    values=cfg.copy()
    if mode=='PressGate':
        power=values.pop('resistance')
        lead=values.pop('lead')
        body,a=swing_press(values,power,lead)
    elif mode=='DrawShelf':
        alpha=values.pop('support')
        timing=values.pop('weight_shift')
        room=values.pop('space')
        look=values.pop('head')
        cup=values.pop('grasp')
        if not (0.<=alpha<=1. and 0.<=timing<=1. and 0.<=room<=1. and 0.<=look<=1.):raise ValueError('support, weight_shift, space, head must each be in [0,1]')
        if cup not in ('close','reach'):raise ValueError('grasp must be close or reach')
        w=tuple(k*timing for k in (.087,.105,.119))+(1.03,)
        body,a=careful_pull(values,None,alpha,w if timing else None,look,room,1 if cup=='close'else 2)
    else:raise ValueError(mode)
    return body,object_tracks(a.scene,a.hz,len(body)),a.events
