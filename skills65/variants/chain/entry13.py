from route_graph13 import traverse
def solve_preset(mode,cfg):
    if mode!='Route':raise ValueError('expected Route')
    x,a=traverse(cfg,debug=True)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
