from vault_finish13 import halt_after
from catch_fix13 import catch_direction
from foot_approach13 import approach
def solve_preset(mode,params):
    if mode=='PressAndSettle':
        x,a=halt_after(params,True)
        import scenery65
        scenery65.capture(getattr(locals().get("a"),"scene",None))
        return x,{},a.events

    if mode=='StepClear':
        cfg=dict(params)
        c=float(cfg.pop('clear_heel',1.))
        if not .0<=c<=1.:raise ValueError('clear_heel range is 0..1')
        x,a=catch_direction(cfg,True)
        x=approach(x,a.t,start=a.onset-.287,strength=c)
        import scenery65
        scenery65.capture(getattr(locals().get("a"),"scene",None))
        return x,{},a.events

    raise ValueError('Choose PressAndSettle or StepClear')
