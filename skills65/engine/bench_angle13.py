"""Choose a clear opening step for exiting a delivery.
The final bearing still belongs to the requested walking direction.
"""
from freight13 import *
def leave_space(a,angle,route,first=107.,reserve=.045,decay=.8,adapt=.0):
    q=a.p;last=q.leave_turn
    # When aligned with a surface, initiate the step away from the near edge.
    # Complete the requested change of direction once the trailing shin passes.
    if not a.put or q.destination<.072 or abs(last)>121.:return angle,route,0.
    k=int(np.clip(round((a.u+.045/a.fast)*a.hz),0,len(a.t)-1))
    pos=a.stations[-1];face=pos.ori@EZ
    near=q.depth*.5+q.put_inset
    foot=min(float(np.dot(pos.anchor-ball(m)[k],face))for m in a.feet)
    gap=foot-near
    free=smoother(gap,.013,.225)
    relief=(1.-free)*.58+.42
    target=first+adapt*(relief-.712)
    if abs(last)>=target+.1:return angle,route,.0
    start=np.sign(last)*max(target,abs(last))
    turn=last-start
    run=q.walk_off*q.leave_speed+.29
    frac=float(np.clip(decay/run,.127,.675))
    arc=((.0,.0),(.48*frac,.066*turn),(1.073*frac,.853*turn),(1.307*frac,turn),(1.,turn))
    return start,arc,reserve*relief*float(smoother(abs(turn),.0,14.))
