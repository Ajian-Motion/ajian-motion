from flight_program13 import take

def solve_preset(mode,cfg):
    x,a,events=take(mode,cfg)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},events
