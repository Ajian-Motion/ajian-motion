from yield_line13 import return_line
def solve_preset(mode,cfg):
    if mode!='PassBy':raise ValueError('Expected a side-step with return')
    x,a=return_line(cfg,True)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
