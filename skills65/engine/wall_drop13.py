"""Moderate the last portion of knee extension when a foot leaves a high rest."""
from wall_walk13 import *
def untuck(x,u,power=1.,profile=1):
    if not u.prop or power<=0:return x
    if power>1. or profile not in (1,2,3,4):raise ValueError('Knee control outside the released range')
    p,r=fk(x);t=u.t;j=u.j
    flex=angle(p[j]-p[j-1],p[j-1]-p[j-2])
    duration=u.arrive-u.depart
    f=(t-u.depart)/duration
    if duration<.22:return x
    start=np.interp(.018,f,flex)
    final=flex[(f>.646)&(f<1.05)].min()
    radius=.159*duration
    relaxed=smooth(flex,radius*u.h)
    middle=1.-smoother(f,-.035,.938)
    desired=final+(start-final)*middle
    if profile==1:goal=relaxed
    elif profile==2:goal=.42*relaxed+.58*desired
    elif profile==3:goal=desired
    else:goal=.37*relaxed+.63*(final+(start-final)*(1.-smoother(f,.034,.969)))
    amount=smoother(f,-.008,.297)*(1.-smoother(f,.735,1.014))*power
    # Move the ankle only in the vertical direction. The forward travel and
    # time of the plant still come from the underlying gait, not from a clip.
    j0=j-2
    target=mix(flex,goal,amount)
    A=length(L[j0+1]);B=length(L[j])
    new_foot=p[j].copy()
    dist=length(flat(p[j]-p[j0]))
    vert=np.sqrt(np.maximum(.003,A*A+B*B+2*A*B*np.cos(target)-dist*dist))
    offset=(p[j0][:,1]-vert)-p[j][:,1]
    # Prevent early contact with the floor as well as late scraping.
    sole=ground(p,r,j)[:,:,1].min(1)
    barrier=np.maximum(.0,sole-.021)
    e=.005
    shift=-barrier+e*np.logaddexp(.0,(offset+barrier)/e)
    shift=shift-e*np.logaddexp(.0,-barrier/e)
    shift=smooth(shift,.021*u.h)
    shift*=smoother(f,-.012,.117)*(1.-smoother(f,.817,1.))
    new_foot[:,1]+=shift
    oldk=p[j-1]-p[j0];oldaxis=unit(p[j]-p[j0])
    center=oldk-oldaxis*dot(oldaxis,oldk)[:,None]
    knee,foot=bend_chain(p[j0],new_foot,unit(center),A,B)
    r[j0]=align(oldk,knee-p[j0])@r[j0]
    r[j-1]=align(p[j]-p[j-1],foot-knee)@r[j-1]
    body=fixq(from_world(x[:,:3].copy(),r))
    out=x.copy()
    for b in [j0,j-1,j]:
        s=3+4*index[b]
        sel=(f>-.012)&(f<1.)
        out[sel,s:s+4]=body[sel,s:s+4]
    return out
def softened(config,debug=False,coef=None,profile=2,power=1.):
    x,u=leave_wall(config,True,coef)
    adjusted=untuck(x,u,power,profile)
    return (adjusted,u)if debug else adjusted
