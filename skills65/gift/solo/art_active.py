"""Limb placements for performances, training and sports. Distances in metres."""
from art_support import *
from feet12 import bend_chain


def leg(s,k,delta,pitch=0.,yaw=0.,knee_out=0.,hint=None):
    """Move one foot relative to the planted shoe after placing the pelvis."""
    j=69 if k<0 else 83
    hip=s.a.at(j)
    shoe=s.a.at(j+2)+delta
    angle=(k*.13+knee_out*RAD)
    pole=s.v(mv(ry(angle),EZ)) if hint is None else s.v(hint)
    reach_limit=length(L[j+1])+length(L[j+2])-.0015
    distance=length(shoe-hip)
    shoe=hip+unit(shoe-hip)*(reach_limit-.0035*np.logaddexp(0.,(reach_limit-distance)/.0035))[:,None]
    knee,ank=bend_chain(hip,shoe,pole,length(L[j+1]),length(L[j+2]))
    for b,v in ((j,knee-hip),(j+1,ank-knee)):
        basis=ry(s.zeros+angle*.72)
        s.a.r[b]=align(mv(basis,L[b+1]),v)@basis
    for b in (j+2,j+3):
        s.a.r[b]=degrees(pitch,yaw)@s.a.r[b]
    return ank


def shoulder(s,k):
    return s.a.at(7 if k<0 else 33)


def reach(s,k,point,radius=.464):
    """Ease near full reach before the IK pass, keeping the elbow supple."""
    root=shoulder(s,k)
    v=s.v(point)-root
    d=length(v)
    span=radius-.011*np.logaddexp(0.,(radius-d)/.011)
    return root+unit(v)*span[:,None]


def open_arm(s,k,offset,normal=None,extension=None,pole=None):
    """Free hand. Offset from shoulder in world coordinates, elbow trails hand."""
    q=shoulder(s,k)+offset
    if normal is None:normal=V(-.61*k,-.77,.17)
    if extension is None:
        extension=offset+V(-k*.09,.055,.21)
    if pole is None:pole=V(.69*k,-.74,-.53)
    return s.palm(k,reach(s,k,q),extension,normal,pole=pole,solver='offset')


def ring_ball(s,name,center,r=.09,tone=GOLD,rotation=ID,**times):
    return s.prop(name,canvas_ball(r,tone),center,rotation,**times)


def line_of_sight(s,azimuth=0.,height=1.45):
    return s.eyes(s.a.root+V(2.*sin(azimuth*RAD),height-.87,2.*cos(azimuth*RAD)),.82)


def accents(u,*beats,span=.051):
    return sum(pulse(u,beat,span)for beat in beats)


class Performer(Shot):
    """Plan the elbow around a round handle, including grip tilt and palm roll."""
    def hand(self,s,target,axis=EY,inward=None,**opts):
        if opts.get('form','shaft')=='shaft' and opts.get('mode','auto')=='auto':
            opts['mode']='power'
        return super().hand(s,target,axis,inward,**opts)
