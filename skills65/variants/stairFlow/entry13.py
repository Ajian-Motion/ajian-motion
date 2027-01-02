"""Independent adaptive stair movement. The earlier controller remains a parallel option."""
from entry_stairflow13 import single_cues
from through_stairs12 import ThroughReturn
from stair_corner13 import StairCorner,cross_stairs
from odd_risers13 import uneven
from free_terrain12 import outdoors
from stair_steady13 import regulate
from step_inertia13 import EntryTuning
def balanced(mode,config,net=None):
    cfg=dict(config)
    arm=cfg.pop('arm_level',1.)
    margin=cfg.pop('allowance',1.215)
    link=cfg.pop('short_balance',1.)
    if not 0.<=link<=1.:raise ValueError('short_balance must be in [0,1]')
    if mode=='StairSingle':
        x,a=outdoors(dict(surface='stairs',params=cfg),True)
        a.events=single_cues(a)
    elif mode in ('StairAngle','StairTurn'):
        corner=mode=='StairAngle'
        q=StairCorner(**cfg) if corner else ThroughReturn(**cfg)
        q.forefoot_depth = .07  # Metres from the leading edge of each uphill tread.
        q.entry=EntryTuning(enter=.965*link,span=1.041,lift=.255*link)
        x,a=(cross_stairs if corner else uneven)(q,True)
    else:raise ValueError('Unknown stair course')
    return regulate(x,a,strength=arm,margin=margin,net=net),a
def solve_preset(mode,cfg):
    y,a=balanced(mode,cfg)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return y,{},a.events
