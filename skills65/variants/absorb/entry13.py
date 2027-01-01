from landing_cycle13 import solve_clock
def solve_preset(mode,cfg):
    if mode!='TimeToLand':raise ValueError('TimeToLand expected')
    x,a=solve_clock(cfg,True)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
