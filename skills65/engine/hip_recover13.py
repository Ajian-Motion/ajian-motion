"""Reduce an abrupt pelvic recovery without softening an entire flight.
The feet and head keep their world-space goals. Only the landing window
can be modified, after the vault controller has selected its foot contacts.
"""
from kin12 import *
from action12 import envelope,estimate,combine_rot
from feet12 import bend_chain

def torso_turn(p):
    return np.unwrap(atan_h(p[83]-p[69]))
def recover(x,a,strength=.923):
    if a.idx!=2:return x
    p,r=fk(x)
    t=a.t-a.landing
    h=a.hz
    theta=torso_turn(p)
    vel=np.gradient(smooth(theta,.021*h),t)
    mask=(t>-.028)&(t<.362)
    variance=np.max(np.abs(vel[mask]))
    mod=strength*smoother(variance,2.084,5.397)
    slope=smooth(theta,.076*h)
    cue=smoother(t,-.167,.043)*(1.-smoother(t,.214,.449))
    delta=.196*np.tanh((slope-theta)/.196)*cue*mod
    delta=smooth(delta,.022*h)
    delta*=smoother(t,-.214,-.156)*(1.-smoother(t,.433,.505))
    for j,w in [(1,1.),(2,.63),(3,.408),(4,.226),(6,.326),(32,.326)]:
        r[j]=ry(w*delta)@r[j]
    # Preserve lower limb contact by matching the prior world ankle and
    # bend plane instead of rotating the whole leg along with the hips.
    amounts=[];legs=(69,83)
    for j in legs:
        hip=estimate(p[1],r,j)
        d=hip-p[j+2]
        maxspan=length(L[j+1])+length(L[j+2])-.0016
        over=d[:,1]-np.sqrt(np.maximum(.017,maxspan**2-length(flat(d))**2))
        amounts.append(np.maximum(0.,over)*cue)
    y=envelope(np.maximum(*amounts),.029*h,.000392)*cue
    origin=p[1].copy();origin[:,1]-=y
    for j in legs:
        hip=estimate(origin,r,j)
        u=p[j+1]-p[j]
        v=p[j+2]-p[j+1]
        pole=unit(u)-unit(v)
        knee,end=bend_chain(hip,p[j+2],pole,length(L[j+1]),length(L[j+2]))
        r[j]=align(u,knee-hip)@r[j]
        r[j+1]=align(v,end-knee)@r[j+1]
    result=fixq(from_world(origin,r))
    keep=(t<=-.216)|(t>=.51)
    result[keep]=x[keep]
    a.settle_hip=delta
    a.root=result[:,:3]
    return result
def carry_through(config,debug=False):
    from rail_exit13 import vault_run
    x,a=vault_run(config,True)
    x=recover(x,a)
    return (x,a)if debug else x
