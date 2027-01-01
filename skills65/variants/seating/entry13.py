"""Seating controls shared by the local presets and the interactive study."""
from seat12 import seat
from kin12 import fk, length
import numpy as np
from seat_transfer13 import step_clear, travel
from barstep13 import step_off
def mark_swing(x,a):
    # Mark when the rear ankle leaves a small envelope around the rest.
    # This follows the actual transfer under changes of height and tempo.
    p,_=fk(x)
    ankle=p[85 if a.exit<0 else 71]
    t=a.t[a.keep]-a.cut0
    lo,hi=(c-a.cut0 for c in a.contacts)
    before=int(np.searchsorted(t,lo))
    step=np.flatnonzero((t>=lo)&(t<hi)&(length(ankle-ankle[before])>=.024))
    if len(step):
        a.events=[['后脚迈出',round(float(t[step[0]]),4)]if name=='脚踏上的脚迈出'else [name,at]for name,at in a.events]
        a.events.sort(key=lambda v:v[1])
def seated(mode,params):
    args=dict(params)
    if mode=='Seat':
        return seat(args,True)
    if mode!='SeatWalk':raise ValueError('Expected a supported seat motion')
    speed=args.pop('speed')
    method=args.pop('path')
    entry=args.pop('entry_side')
    transfer=args.pop('transfer')
    knee=args.pop('knee')
    if not 0.<=transfer<=1. or knee not in ('simple','float'):
        raise ValueError('transfer must be in [0,1] and knee must be simple or float')
    if method=='first':
        return step_off(travel(args,entry),speed)
    opts=dict(learn=transfer,knee=knee)
    if method=='through':opts.update(revision=False)
    elif method=='soft':opts.update(drive=.916,descent=.831,flex=1.19,lift=.63,step=-.021,offset=.424,pace=.775)
    elif method!='release':raise ValueError('Choose first, through, release or soft')
    x,a=step_clear(args,speed,entry,**opts)
    if method in ('release','soft'):
        mark_swing(x,a)
    # Assert the route in the reference frame of the seat, including after
    # changing the launch foot or travel direction through the CLI.
    if args['action']=='both' and entry!='auto':
        same=(x[0,0]>0)==(x[-1,0]>0)
        good={'return':same,'opposite':not same,'left':x[0,0]<0,'right':x[0,0]>0}
        if not good[entry]:raise ValueError('Start location was not respected')
    return x,a
def solve_preset(mode,cfg):
    x,a=seated(mode,cfg)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
