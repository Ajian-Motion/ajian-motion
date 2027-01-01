from retime_stride13 import reverse_run
def solve_preset(mode,cfg):
    if mode!='ReverseRun':raise ValueError('Expected a sprint reversal')
    x,state=reverse_run(cfg,True)
    return x,{},state.events
