"""Delivery with the first outgoing stance corrected. Preserves the incoming contact."""
from entry_smoothload13 import carry_from
from support_arc13 import support_arc,fixq,from_world
from objects12 import object_tracks
def deliver(cfg,weights=None,recovery=None,net=None):
    p=dict(cfg)
    foot=p.pop('support','transfer')
    x,a=carry_from(p,weights,recovery,net)
    if foot not in ('transfer','heel','none'):raise ValueError('choose support: transfer / heel / none')
    if foot!='none' and p['walk_off']:
        if foot=='transfer':support_arc(a,.57,.79,.4,.0)
        elif foot=='heel':support_arc(a,.0,.82,.46,.0)
        x=fixq(from_world(a.root,a.r))
    return x,a
def solve_preset(mode,cfg):
    if mode!='Freight':raise ValueError('expected Freight')
    x,a=deliver(cfg)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
