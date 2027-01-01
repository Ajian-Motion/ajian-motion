"""I9 | Continue the last step of a stationary pivot into the lift.
Try the admissible stance directions in contact space prior to solving.
"""
from haul_clock13 import *
from swing_load13 import see
def closing_penalty(a):
    d=clone_state(a)
    if d.pick:passage(d,False)
    if d.put:passage(d,True)
    vals=[see(f,d.t,d.hz)for f in d.feet]
    low=np.minimum(vals[0].y,vals[1].y)
    travel=np.minimum(vals[0].free,vals[1].free)
    # A sustained loss of ground on both sides matters more than a
    # free heel. Contact is scored before the limb solver.
    gap=np.maximum(low-.006,.0)
    return float(gap.max()+1.41*gap.sum()/d.hz+.0019*travel.max()),float(low.max())
def choose_station(a,choose=True,reserve=True):
    p=a.p
    if a.walking or not(p.turn and a.put):return a
    cost,ground=closing_penalty(a)
    selected=a;flipped=False
    prior=cost
    if choose and p.lead=='auto' and cost>.0019:
        proposal=replace(p,lead=('left'if a.left>0 else'right'))
        other=transport_clock(proposal)
        alt,h0=closing_penalty(other)
        if alt+.0007<cost:
            selected=other;cost=alt;ground=h0
            selected.p=p;flipped=True
    base=selected
    # If a fixed leading foot was requested, move the lift moment
    # within the recovery. The pivot itself keeps its original speed.
    if reserve and ground>.009:
        for interval in (.089,.163,.241,.328):
            c=clone_state(base)
            c.u=base.u+round(interval/base.fast*base.hz)/base.hz
            rem=c.t[-1]-c.u
            if rem*base.fast<.886:break
            alt,h0=closing_penalty(c)
            if alt+.00065<cost:
                selected=c;cost=alt;ground=h0
            if ground<.008:break
    selected.placement=dict(old=prior,new=cost,flip=flipped,extra=selected.u-base.u)
    return selected
