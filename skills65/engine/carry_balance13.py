"""Keep the pendular weight transfer feasible during large turn-outs.
Room is estimated from the actor's two segment lengths, footwear roll,
pelvis orientation and its intended height, using the planned poses only.
"""
from haul_steps13 import *
from single_glide13 import single_arc
def leg_pressure(b,goal=None):
    body=b.root if goal is None else goal
    result=[]
    for leg,f in zip((69,83),b.feet):
        a=length(L[leg+1]);c=length(L[leg+2])
        cap=a*a+c*c+2.*a*c*np.cos(.217)
        hip=body+mv(b.pre[1],L[leg])
        d=hip-f['ank']
        fall=d[:,1]-np.sqrt(np.maximum(.005,cap-length(flat(d))**2))
        result.append(np.maximum(.0,fall))
    return np.stack(result,1)
def pose_shift(a,amount,soft=.057):
    first,second=a.launch
    t=a.t;h=a.hz
    old=a.root.copy();goal=old.copy()
    gate=smoother(t,first.first-.193,first.peak-.143)*(1.-smoother(t,second.peak+.062,second.last+.193))
    for _ in range(4):
        change=np.zeros_like(goal)
        total=np.zeros_like(t)
        for j,f in zip((69,83),a.feet):
            hip=goal+mv(a.pre[1],L[j])
            diff=hip-f['ank']
            u=length(L[j+1]);v=length(L[j+2])
            reach=u*u+v*v+2*u*v*np.cos(.241)
            ray=diff*V(1.,.0,1.)
            radius=np.sqrt(np.maximum(.016,reach-(diff[:,1]-.016)**2))
            debt=np.maximum(.0,length(ray)-radius)
            change+=unit(ray)*debt[:,None]
            total+=smoother(debt,.0,.016)
        value=change/np.maximum(1.,total[:,None])
        goal-=smooth(value,.042*h)*.646*gate[:,None]
    path=smooth(goal-old,soft*h)*gate[:,None]
    a.root=old+amount*path
    a.compensate=path
def arc_gate(a,u,v,w0):
    t=a.t
    p=length(flat(np.diff(a.root,axis=0)))
    g=np.r_[.0,np.cumsum(p)]
    h=np.interp([u,v],t,g)
    if h[1]-h[0]<.12:return smoother(t,u,v)
    x=(g-h[0])/(h[1]-h[0])
    return smooth(mix(smoother(t,u,v),ease(x,.0,1.),w0),.033*a.hz)
def stable_turn(a):
    if not a.walking or abs(a.depart)<.001:return
    first,second=a.launch
    f=shoe(a.feet,first.s);g=shoe(a.feet,second.s)
    t=a.t
    pos=ball(f);support=ball(g)
    meet=np.argmin(abs(t-(first.last*.73+second.first*.27)))
    gap=(pos[meet]-support[meet])*V(1.,.0,1.)
    r=length(gap)
    arc=max(.0,min(.384,r-.584))
    # Accommodate the current ankle height and pelvis tilt. A very wide
    # stance on the outside of a turn can waste much of the second stride.
    excess=np.max(leg_pressure(a)[(t>=first.peak-.12)&(t<=second.peak+.126)])
    effort=limit((excess-.012)*1.09,.0,.312,.005)
    amount=np.clip(mix(arc,effort,.454),.0,.36)
    delta=(gap/max(r,.06))*amount
    trace=arc_gate(a,first.peak-.128,second.peak+.041+.066,.26)
    for leg,s in ((f,first),(g,second)):
        w=smoother(t,s.first-.049,s.last+.05)
        leg['ank']-=w[:,None]*delta
    a.root-=trace[:,None]*delta
    a.shrink=delta
    # The end shelf belongs to the disposal stance. Only the route
    # between supports changed. Keep the hand reach at the destination.
    for b in a.stations:
        if b.put:b.anchor=b.anchor-delta
    a.before[:,:3]=a.root
    pose_shift(a,.88,.063)
    a.tightness=excess
    single_arc(a,.976,-.088,.033,.026)
