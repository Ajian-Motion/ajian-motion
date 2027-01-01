"""Offline stair generation with one support sequence and no source samples."""
from dataclasses import replace
from stair_carry13 import apply_response,CarryResponse,plans
from odd_risers13 import uneven
from stair_corner13 import cross_stairs
from free_terrain12 import outdoors

def single_cues(a):
    p=plans(a)[0]
    dt=p.duration
    return [['进入楼梯',float(p.ticks[0])],['沿阶向下' if p.down else '沿阶向上',float(p.ticks[1])],
            ['末级承重',float(p.ticks[-1])],['离梯',min(float(p.ticks[-1]+dt),float(a.t[a.window][-1]))]]

def stairs_action(mode,config,net=None):
    cfg=dict(config)
    policy=cfg.pop('arm_mode','model');level=cfg.pop('arm_level',1.)
    if not 0.<=level<=1.:raise ValueError('Use arm_level between 0 and 1')
    if mode=='StairSingle':
        x,a=outdoors(dict(surface='stairs',params=cfg),True)
        a.events=single_cues(a)
    elif mode=='StairTurn':
        x,a=uneven(cfg,True)
    elif mode=='StairAngle':
        x,a=cross_stairs(cfg,True)
    else:raise ValueError('Unknown stair course')
    c=CarryResponse()
    if level<1.:
        c=replace(c,up=c.up*level,down=c.down*level,amplitude=1.-level*(1.-c.amplitude))
    y=apply_response(x,a,policy,net=net,settings=c) if level>0. else x.copy()
    return y,a
def solve_preset(mode,cfg):
    y,a=stairs_action(mode,cfg)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return y,{},a.events
