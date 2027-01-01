"""Keep room to flex the elbows while bringing a low two-hand load past the knees."""
from frame_freight13 import *
def armway(a,depth=.122,share=.34):
    if not a.stations:return
    key=ry(a.yawBox);forward=mv(key,EZ)
    shoulder=.5*(estimate(a.root,a.r,7)+estimate(a.root,a.r,33))
    offset=dot(forward,a.itemCenter-shoulder)
    onset=np.zeros(len(a.t))
    for b in a.stations:
        factor=1.-smoother(b.height,.268,.609)
        unlock=smoother(b.u,.056,.246)*(1.-smoother(b.u,.598,.924))
        onset=np.maximum(onset,unlock*factor)
    if not onset.any():return
    # A handle coming vertically below its shoulder over-constrains
    # the forearm: let the trunk come up as the hands clear the knees.
    hz=a.hz
    space=depth+.035*(a.p.depth-.226)
    debt=space-offset
    missing=.5*(debt+np.hypot(.011,debt))
    active=onset*envelope(missing*onset,hz*.084,.001)
    send=limit(smooth(active,.048*hz),.0,.148,.002)
    if share:
        lever=np.maximum(.192,shoulder[:,1]-a.root[:,1])
        angle0=limit(share*send/lever,.0,.176,.017)
        for j,amount in ((1,.57),(2,.82),(3,1.),(6,1.),(32,1.)):
            a.r[j]=key@xyz(-angle0*amount,a.zero,a.zero)@tr(key)@a.r[j]
        a.lean-=angle0
        a.cost+=with_legs(a,a.root)
        newer=.5*(estimate(a.root,a.r,7)+estimate(a.root,a.r,33))
        send=send-dot(forward,shoulder-newer)
    a.itemCenter+=forward*send[:,None]
def open_angle(a,s,center,guide):
    # Steer in the tray's frame. Relax the usual downward pole when
    # looking almost straight down along the shoulder-to-handle vector.
    base=ry(a.yawBox)
    start=estimate(a.root,a.r,wrist(s)-2)
    down=-dot(unit(center-start),EY)
    close=smoother(down,.683,.998)*smoother(length(center-start),.127,.274)
    add=mv(base,V(.026*s*close,.345*close,-.275*close))
    return guide+add
def pass_with(a,depth=.122,share=.34,direct=True):
    arrange(a,(lambda st:armway(st,depth,share)) if depth else None,open_angle if direct else None)
