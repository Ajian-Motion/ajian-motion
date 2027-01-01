"""Low side approach in a moving frame.
Use the available lateral sweep after the initial body inclination,
without stepping toward the item or delaying the next foothold.
"""
from porter13 import *

def later(a,g,anchor):
    stamp=int(np.clip(anchor,g.i,len(a.t)-1))
    if stamp==g.i:return
    g.i=stamp
    g.t=float(a.t[stamp])
    g.dt=a.t-g.t
    g.lead=float(dot(g.point-a.path[stamp],a.axes[stamp,:,2]))
    schedule_goal(a,g)

def offset(a,g,weight):
    factor=ease(g.width,.376,.601)
    cost=(.101+.038*g.low)*g.depth*(.49+.51*factor)
    return min(.14,weight*cost/max(1.03,g.speed))

def approach(a,g,weight):
    if g.place or g.outer or g.depth<=.001:return
    later(a,g,round((g.t+offset(a,g,weight))*a.hz))

def predict(a,g,old,mode=1.):
    # Compute the best release direction on a first forecast of the
    # moving shoulder. Avoid contacting too far behind the body.
    shift=offset(a,g,mode)
    j=wrist(g.s)-2
    shoulder=estimate(old.root,old.r,j)
    t=old.t
    diff=mv(tr(old.axes),g.point-shoulder)
    distance=length(diff)
    direction=diff[:,2];lag=t-g.t
    residual=np.clip((distance-.448)/.073,.0,4.)
    forward=np.clip((.114-direction)/.096,.0,4.)
    time=(lag-.55*shift)/.138
    cost=(residual**2+.52*forward**2)+.78*time**2
    cost+=np.maximum(.0,(lag-.131)*47.)**2
    cost[lag<-.00001]=99999.
    cost[lag>min(.157,.165/max(.945,g.speed))]=99999.
    return int(np.argmin(cost))
