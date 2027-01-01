"""I9 | The last stride also prepares a lift. No separate resting beat.
The route and the lift are solved on the same clock. The ball of the
supporting foot anchors the alignment; a free foot receives the offset.
"""
from haul_steps13 import *
def entry_course(q,side=True):
    h=q.hz
    d=q.approach_turn
    turns=()if abs(d)<.0001 else ((.0,-d),(.279,-d*.894),(.66,-d*.138),(.902,.0),(1.,.0))
    c=Course(hz=h,stance=.213+.018*q.load,life=q.life*.873,seed=q.seed+2277,
          levels=((.0,q.before),(q.entry_speed,q.inbound),(.0,1.321)),
          turns=turns,left_lead=side,brake=.894,readiness=.832,pickup=.893)
    x,b=course(c,True)
    ti=b.window;t=b.t[ti];heading=b.h[ti]
    r={j:v[ti]for j,v in b.world.items()}
    feet=[{**{k:np.broadcast_to(f[k],len(b.t))[ti].copy()for k in ('yaw','pole','p','toe')},
            'ank':f['ank'][ti].copy(),'s':f['s']}for f in b.feet]
    for f in feet:f['pole']+=heading
    start,last=active_soles(feet,t,h)
    return NS(t=t,h=heading,r=r,feet=feet,launch=start,stop=last,root=x[:,:3].copy(),end=b.ramps[-1].t1)
def choose_entry(q):
    if not q.inbound:return q,None
    # The initial lift stance is chosen by the requested side, or by
    # the turn away when the lead side is left free.
    side=1 if q.lead=='right'or (q.lead=='auto' and (q.departure or q.turn)>=0.)else -1
    v=entry_course(q,side<0)
    if v.stop[-1].s!=side:
        other=entry_course(q,side>0)
        if other.stop[-1].s==side:v=other
        else:raise ValueError('no arrival for requested support side')
    final=v.stop[-1]
    old=replace(q,before=.0)
    if q.travel:
        elapsed,_,_,rate=timing(old)
    else:
        rate=q.pace*(1.02-.066*q.load)
        elapsed=round((.796+.151*ease(q.height+q.size*q.grip,.796,1.26)+.051*q.load)*q.hz/rate)/q.hz
    # As the hand goes lower relative to the loaded shoulder, the
    # preparation can start earlier, before the last step has landed.
    low=1.-ease(q.height+q.size*q.grip,.257,.756)
    align=final.peak+(.491+.035*low+.041*q.load)/rate
    hold=max(align,final.last+.133+.036*low)
    lead=side
    v.lead=lead;v.contact=hold
    preroll=round((hold-elapsed)*q.hz)/q.hz
    if preroll>9.:raise ValueError('initial pause and approach too long')
    return replace(q,before=preroll),v
def integrate_entry(a,v,guard=True):
    if v is None:return
    h=a.hz;t=a.t;n=len(t);tip=v.stop[-1]
    if tip.s!=a.left:raise ValueError('incoming step changed sides')
    latch=round((a.c-.136/a.fast)*h)
    base=np.arange(n)
    source=np.minimum(base,len(v.t)-1)
    # The planted forefoot at the end of braking stays where it is. The
    # incoming trajectory can curve before this point without drifting.
    anchor=ball(shoe(a.feet,-tip.s))[latch]
    old=ball(shoe(v.feet,-tip.s))[-1]
    offset=(anchor-old)*V(1.,.0,1.)
    dv=v.root[source]+offset
    upper=smoother(t,tip.first-.121,tip.peak+.176)
    touch=smoother(t,tip.first-.052,tip.last+.071)
    y=smoother(t,tip.first-.116,tip.peak+.153)
    a.h=mix(v.h[source],a.h,upper)
    # Align the chest, head and arms with the task on the same clock.
    # Let the fingers transition to the grip later in brace_arms/grips.
    for j in a.r:
        if not j or j not in v.r:continue
        signal=upper
        if j==1:signal=touch
        if j in (4,5):signal=smoother(t,tip.first-.429,tip.peak-.024)
        a.r[j]=blend(v.r[j][source],a.r[j],signal)
        a.pre[j]=blend(v.r[j][source],a.pre[j],signal)
    body=combine(dv,a.root,touch)
    body[:,1]=mix(dv[:,1],a.root[:,1],y)
    a.root=body
    # The proposed stationary lift already has a first step. Replace
    # its approach arc with the last incoming arc, retaining one peak.
    for f,g in zip(a.feet,v.feet):
        target=ball(f)
        incoming=ball(g)[source]+offset
        lead=f['s']==tip.s
        if lead:
            start=tip.first-.028;stop=tip.last+.011
            prog=smoother(t,start,stop)
            v1=(target[latch]-incoming[-1])*V(1.,.0,1.)
            incoming+=v1*prog[:,None]
            incoming[:,1]+=.027*ease(length(v1),.086,.364)*np.sin(np.pi*prog)**2
            fade=smoother(t,tip.last-.036,a.c-.041)
        else:
            prog=smoother(t,tip.first-.046,tip.peak+.217)
            fade=smoother(t,tip.first+.059,tip.peak+.127)
        new=combine(incoming,target,fade)
        for k in ('p','yaw','toe','pole'):
            use=prog if k in ('yaw','pole')else fade
            f[k]=mix(g[k][source],f[k],use)
        place_ankle(f,new)
    if guard:
        from swing_load13 import heel_ready
        ready=clone_state(a)
        heel_ready(ready,None,'same')
        attach=1.-smoother(t,a.c-.14,a.c-.017)
        for j,f in enumerate(a.feet):
            f['ank']+=EY*(ready.relief[:,j]*attach)[:,None]
    a.cost+=with_entry_legs(a)
    a.reached=tip
    a.incoming=v.launch[0]
    a.entryStart=v.stop[-2]
    a.entryOffset=offset
def with_entry_legs(a):
    feet=[dict(f,pole=wrap(f['pole']-a.h))for f in a.feet]
    return legs_from_anchors(a.root,a.r,feet,a.hz,.16,.073,heading=a.h)
