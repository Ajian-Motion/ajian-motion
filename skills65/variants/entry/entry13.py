from gate_clear13 import arrival
from wall_drop13 import softened
def solve_preset(mode,cfg):
    data=cfg.copy()
    if mode=='SoftWall':
        power=float(data.pop('soften'))
        if not 0. <= power <= 1.:raise ValueError('Choose soften between 0 and 1')
        x,a=softened(data,True,power=power)
    elif mode=='Entry':
        choices={'prior':0,'fixed':1,'learned':6}
        which=data.pop('response')
        if which not in choices:raise ValueError('Choose prior, fixed or learned')
        x,a=arrival(data,True,choice=choices[which])
    else:raise ValueError('Expected SoftWall or Entry')
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
