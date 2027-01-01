"""I8 | Resolve reach conflicts from actual world-space contact.
If a prop is beyond the hand, don't mime a pickup and subsequently place
nothing. If a shelf is missed after acquisition, continue carrying.
"""
from withdraw13 import *
def resolve_jobs(base,jobs,net,arm=lift_away):
    active=copy(base)
    active.denied={}
    for _ in range(len(jobs)*2+1):
        a=simulate(active,jobs,net,arm)
        failed=None
        for f in a.trips:
            g,d=f.incoming,f.outgoing
            if not usable(g)or g.abort:continue
            if not f.got:
                failed=(f.idx,False),g.gap
                break
            if usable(d) and not f.placed:
                failed=(f.idx,True),d.gap
                break
        if failed is None:return a
        key,gap=failed
        if key in active.denied:raise ValueError('unresolved conflicting parcel requests')
        active.denied[key]=float(gap)
    raise ValueError('too many conflicting requests')
def reconcile(a,f,net):
    return lift_away(a,f,net)
reconcile.resolve=resolve_jobs
def visit(q,debug=False,*,models=None):
    return show_delivery(q,debug,models=models,driver=reconcile)
