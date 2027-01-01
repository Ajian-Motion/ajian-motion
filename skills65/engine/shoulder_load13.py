"""I9 | Weight transfer while reaching, recovery as the actor turns.
The support and the user's effort set the amplitude rather than two
mirrored arm trajectories keyed to the object alone.
"""
from freight13 import *
def take_weight(a,bias=1.):
    p=a.p;t=a.t;h=a.hz
    for b in a.stations:
        side=1 if b.put else -1
        u=b.u;leg=b.ori
        # Finite reach: deeper shelves invite the knees to flex and
        # the rear heel to lift a little at the same time as the hands.
        reach=p.put_inset if b.put else p.take_inset
        span=ease(reach,.013,.173)
        start=ease(b.height,.422,.774)*(1.-ease(b.height,1.012,1.374))
        power=(.246+.754*span)*start
        if power<.003:continue
        above=b.height
        intent=(.729 if b.put else 1.)*(.797+.39*a.load)*bias
        # Measured suppression of unnecessary crouching for high arrivals.
        amplitude=power*intent
        target=leg[:,2]
        index0=int(round(b.c*h))
        foot0=dot(a.feet[0]['ank'][index0]-a.feet[1]['ank'][index0],target)
        lead=-1 if foot0>.0 else 1
        stance=smoother(u,-.527,-.036)*(1.-smoother(u,.058,.483))
        long=smoother(u,-.622,-.073)*(1.-smoother(u,.146,.577))
        gain=amplitude*(.372*long+.628*stance)
        await0=smoother(u,-.467,.042)*(1.-smoother(u,.053,.428))
        fall=(.046 if not b.put else .032)*gain
        lateral=lead*(.017*gain+.007*amplitude*await0)
        back=-.018*gain+.013*amplitude*await0
        a.root+=mv(leg,V(lateral,-fall,back))
        # Pelvis and shoulder can move independently across a high shelf.
        # Limit the twist near contact with both hands fixed.
        turn=lead*power*(.071+.016*a.load)*bias*long
        roll=lead*(.013*gain+.008*amplitude*await0)
        for j,amount in ((1,-1.),(2,-.382),(3,.326),(6,.407),(32,.407)):
            pitch=.041*gain if j!=1 else .021*gain
            a.r[j]=leg@xyz(pitch,amount*turn,roll*amount)@leg.T@a.r[j]
        a.lean+=.041*gain
        a.spin+=.326*turn
        rear=shoe(a.feet,-lead)
        fixed=ball(rear)
        weight=.197*gain*(1.-ease(abs(rear['p']),.108,.492))
        rear['p']+=weight
        rear['toe']+=.18*weight
        place_ankle(rear,fixed)
    a.cost+=with_legs(a,a.root)
def leave_arms(a,amount=.89):
    if not a.p.walk_off:return
    q=a.p;h=a.hz;r=a.r;t=a.t
    # Keep the lead arm closer to the body. A gentle counter-swing
    # follows the foot passing the other leg. The effect fades during
    # the first two steps and does not extend into the cruise.
    first,second=a.leave.b.launch
    side=first.s
    u=(t-a.u)*a.fast
    t0=a.leave.t+first.peak
    t1=a.leave.t+second.peak
    early=smoother(u,.056,.358)
    active=early*(1.-smoother(t,t0+.047,t1+.024))
    tilt=ry(atan_h(mv(r[3],EX)))
    swing=amount*(.647+.374*ease(abs(q.leave_turn),73.,136.))
    for k,s in ((9,-1),(35,1)):
        withStep=side*s
        # An arm on the inside of a turn recedes while the other one
        # continues to carry a small flexion after the hands part.
        roll=s*.041*active*swing
        sweep=-withStep*.078*active*swing
        raiseArm=amount*(.037-.093*withStep)*smoother(u,.088,.401)*(1.-smoother(t,t0+.121,t1-.057))
        upper=tilt@xyz(-sweep+.062*active*swing,roll*.73,roll)@tr(tilt)
        fore=tilt@xyz(-sweep-raiseArm-.027*active,roll*.73,roll)@tr(tilt)
        r[k-2]=upper@r[k-2]
        for j in range(k-1,k+16):r[j]=fore@r[j]
