"""Keep a continuous arc for the first opening step. Adjust the horizontal
point near the ball of the foot, not a hull all the way to the heel.
"""
from haul_steps13 import *
from transfer_foot13 import central_marker
def point_toe(f):
    j=71 if f['s']<0 else 85
    r={j:ry(f['yaw'])@xyz(f['p'],.0,.0),j+1:ry(f['yaw'])@xyz(f['toe'],.0,.0)}
    p={j:f['ank'],j+1:f['ank']+mv(r[j],L[j+1])}
    return central_marker(p,r,j),ground(p,r,j)
def single_arc(a,shape=.786,phase=.0,scale=.052,lateral=.0):
    if not a.walking or abs(a.depart)<.001:return
    first,second=a.launch;t=a.t;h=a.hz
    f=shoe(a.feet,first.s)
    toe,floor=point_toe(f)
    # Keep the planted extremes and find an intermediate sideways lift.
    start=first.first-.041;stop=first.last+.041
    i0,i1=np.clip(np.rint(np.array([start,stop])*h).astype(int),1,len(t)-2)
    delta=toe[i1]-toe[i0]
    chord=delta*V(1.,.0,1.)
    gap=length(chord)
    if gap<.123:return
    side=unit(cross(EY,chord))
    coord=dot(toe-toe[i0],side)
    taper=smoother(t,start,start+.116)*(1.-smoother(t,stop-.096,stop))
    fraction=np.clip((t-start)/(stop-start),.0,1.)
    weight=np.sin(PI*fraction)**2
    bow=np.sum(weight*coord)/max(.001,np.sum(weight*weight))
    height=float(np.clip(bow,-.133,.133))
    z=smoother(fraction,0.,1.)
    phase1=z+phase*(z-z**2)
    lateral0=height*weight
    aim=toe[i0]+chord*phase1[:,None]+side*lateral0[:,None]
    change=(aim-toe)*V(1.,.0,1.)
    change-=side*dot(change,side)[:,None]*lateral
    correction=smooth(change*taper[:,None],scale*h)
    f['ank']+=correction*shape
    a.gliding=correction
