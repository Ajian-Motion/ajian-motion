from rise_heel13 import clear_pass
def solve_preset(kind,inputs):
    if kind!='ClearPass':raise ValueError('Expected ClearPass')
    x,a=clear_pass(inputs,True)
    import scenery65
    scenery65.capture(getattr(locals().get("a"),"scene",None))
    return x,{},a.events
