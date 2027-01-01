from ways13 import perform
def solve_preset(mode,cfg):
    body,a,events=perform(mode,cfg)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return body,{},events
