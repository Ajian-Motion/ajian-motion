from low_bar13 import step_across
from step_space13 import cross_beam
def solve_preset(kind,inputs):
    if kind=='StepOver':x,a=step_across(inputs,True)
    elif kind=='OverBeam':x,a=cross_beam(inputs,True)
    else:raise ValueError('Expected low beam type')
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
