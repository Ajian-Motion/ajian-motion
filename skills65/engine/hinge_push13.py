"""Load a moving lever progressively, with the stance leg and door on the same clock.
resistance is an acting control. It is not an estimate of a door's mass.
"""
from swingdoor12 import *
from kin12 import *
def inertia(a,amount):
    t=a.t;u=a.clock;s=a.sign
    gain=amount*(.75 if a.crossing else 1.)*(1.-.244*ease(a.p.speed,1.05,1.74))
    if not gain:return
    lag0=.057 if a.lever else .043
    delayed=lag0*gain*smoother(u,-.121,.107)*(1.-smoother(u,.202,.749))
    start=a.opening.copy()
    travel=t-delayed
    if np.any(np.diff(travel)<0):raise ValueError('hinge delay exceeds travel')
    a.opening=np.interp(travel,t,start)
    previous=a.end
    a.end=float(np.interp(a.end,travel,t))
    change=ry(-s*(a.opening-start))
    a.rot=change@a.rot
    a.hub=a.hinge+mv(change,a.hub-a.hinge)
    rel=tr(ry(-s*start))@a.bar
    arm=np.arctan2(rel[:,1,0],rel[:,0,0])
    late=smoother(u,.091,.32)
    droop=np.interp(t-(a.end-previous)*late,t,arm)
    a.bar=a.rot@xyz(a.zero,a.zero,droop)
    if a.lever:
        a.path_goal=a.hub+mv(a.bar,-s*.126*EX)
    else:
        a.path_goal=a.hinge+mv(a.rot,V(s*a.radius,a.endpoint,-.043))
def load_body(a,effort):
    if not effort:return
    # The thorax inclines into contact, compresses the shoulder and then
    # extends with the hand. The palm and the door see the same path.
    t=a.t;u=a.clock;s=a.side;h=a.heading;z=a.zero
    v=(t-a.end)*a.rate
    scale=(.736 if a.crossing else 1.)*(.697+.303*ease(a.p.height,.881,1.218))
    w=effort*scale*smoother(u,-.358,.153)*(1.-smoother(v,-.054,.443))
    loaded=w*(1.-smoother(u,.118,.297))
    after=w*smoother(u,.081,.33)
    angle=.133*w+.021*loaded
    cant=s*(-.027*w+.009*after)
    for j,k in ((2,.63),(3,1.),(4,.538),(5,.191),(6,.98),(32,.98)):
        a.r[j]=a.axes@xyz(angle*k,.0,cant*k)@tr(a.axes)@a.r[j]
    k=wrist(s)-3
    a.r[k]=a.r[k]@xyz(.044*loaded,s*(.155*loaded-.098*after),s*(-.134*loaded-.062*after))
    for j in range(wrist(-s)-2,wrist(-s)+16):
        a.r[j]=a.axes@xyz(.116*w,.0,-.041*s*w)@tr(a.axes)@a.r[j]
def swing_press(q,resistance=.68,lead=.74):
    q=SwingDoor(**q) if isinstance(q,dict)else q
    if not (0.<=resistance<=1.25 and .0<=lead<=1.32):raise ValueError('door controls exceed current range')
    a=open_clock(q.closed())
    inertia(a,resistance)
    door_body(a);load_body(a,lead);door_arm(a);door_unit(a)
    if resistance:
        for label in a.events:
            if label[0]=='门扇转动':label[1]=float(np.interp(.021,np.maximum.accumulate(a.opening),a.t))
        a.events.sort(key=lambda v:v[1])
    x=fixq(from_world(a.root,a.r))
    if not np.isfinite(x).all():raise ValueError('non-finite doorway')
    if not np.array_equal(a.base[:,:3],x[:,:3]):raise ValueError('door disturbed the walking path')
    return x,a
