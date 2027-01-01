"""Offline shared walking and weight transfer."""
from wall_walk13 import leave_wall
def solve_preset(mode,cfg):
    if mode!='WallWalk':raise ValueError('Expected wall start')
    x,u=leave_wall(cfg,True)
    return x,{},u.events
