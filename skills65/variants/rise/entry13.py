from step_jump13 import solve_rise
from edge_up13 import rise_up
def solve_preset(mode,params):
    if mode=='UpStep':x,a=rise_up(params,True)
    elif mode=='ApproachStep':x,a=solve_rise(params,True)
    else:raise ValueError('Expected a running jump to higher ground')
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
