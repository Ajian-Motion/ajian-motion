"""Task interface for obstacle traversal.
Produces the skeleton, procedural stage description and editable event timeline.
"""
from rail_exit13 import Fly
from hip_recover13 import carry_through
from leap_route13 import Leap,fly_through
from edge_down13 import StepOff,leave_edge
from free_knees13 import guard

def events(mode,a):
    high=a.onset
    low=a.landing
    if mode=='Rail':
        tag=['单手借力','双手借力','侧身过墙'][a.idx]
        events=[['离地',high],[tag,high+[.472,.298,.389][a.idx]*a.d]]
        if a.p.exchange:events.append(['换手',high+.613*a.d])
        events+=[['第一脚落地',low],['第二脚接跑',a.second]]
    else:
        events=[['离沿' if mode=='StepOff'else'起跳',high],
                ['下落'if mode=='StepOff'else'越过',high+.467*a.d],['着地',low]]
    out=getattr(getattr(a,'task',None),'departure',getattr(a.p,'departure',.0))
    events.append(['出弯' if abs(out)>18. else '继续跑',min(low+.898,a.t[-1]-.017)])
    return [[name,round(float(t),5)]for name,t in events]

def take(mode,settings):
    if mode=='Rail':x,a=carry_through(Fly(**settings),True)
    elif mode=='Leap':x,a=fly_through(Leap(**settings),True)
    elif mode=='StepOff':x,a=leave_edge(StepOff(**settings),True)
    else:raise ValueError('unknown traversal task '+mode)
    if mode=='Rail':x=guard(x,a)
    return x,a,events(mode,a)
