"""Private adjustable labor controllers, no recording access."""
from soil_basket13 import make_soil
from wipe_shift13 import exchange
from yard12 import yard
from fixture12 import bimanual
from objects12 import object_tracks
def perform(mode,cfg):
    return {'Yardwork':yard,'EarthBasket':make_soil,'Fixture':bimanual,'TrayExchange':exchange}[mode](cfg,True)
def solve_preset(mode,cfg):
    x,a=perform(mode,cfg)
    return x,object_tracks(a.scene,cfg['hz'],len(x)),a.events
