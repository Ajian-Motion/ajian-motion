from catch_fix13 import catch_direction
def solve_preset(mode,cfg):
    if mode!='RecoverDirected':raise ValueError('Expected an empty-hand recovery')
    x,a=catch_direction(cfg,True)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
