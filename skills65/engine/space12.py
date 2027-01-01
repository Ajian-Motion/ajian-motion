"""Shared local clearance. Choose a knee direction for the entire reach.
Scoring the complete arc avoids switching a knee at the closest frame."""
from action12 import *
from feet12 import solve_legs
def segment_space(a,b,c,d):
    u=b-a;v=d-c;w=a-c
    aa=dot(u,u);bb=dot(u,v);cc=dot(v,v);dd=dot(u,w);ee=dot(v,w)
    den=np.maximum(1.e-10,aa*cc-bb*bb)
    t=np.clip((bb*ee-cc*dd)/den,.0,1.)
    q=np.clip((ee+t*bb)/np.maximum(cc,1.e-10),.0,1.)
    t=np.clip((bb*q-dd)/np.maximum(aa,1.e-10),.0,1.)
    q=np.clip((ee+t*bb)/np.maximum(cc,1.e-10),.0,1.)
    return length(w+t[...,None]*u-q[...,None]*v)
def guard_leg(a):
    if a.floor<.047 and a.low<.5:return
    r=a.r;root=a.root;f=a.feet[1]
    hip=estimate(root,r,83)
    foot=f['ank']
    u=unit(foot-hip)
    A,B=length(L[84]),length(L[85])
    d=length(foot-hip).clip(abs(A-B)+.00016,A+B-.00016)
    proj=(A*A-B*B+d*d)/(2*d)
    mid=hip+proj[:,None]*u
    extent=np.sqrt(np.maximum(.0,A*A-proj*proj))
    arm=estimate(root,r,33)
    fore=estimate(root,r,34)
    hand=estimate(root,r,35)
    point=a.contact.point
    other=estimate(root,r,70)
    v=f['pole'];yaw0=f['yaw']
    active=a.legs+.319*a.low*(1.-a.legs)
    bias=limit(v-yaw0,-.437,.574,.062)
    base=yaw0+bias
    delta=np.array([.0,-.13,.128,-.267,.269,-.416,.428,-.574,.542,-.724,-.857])[:,None]
    poles=yaw0+limit(base-yaw0+active*delta,-.56,.764,.047)
    hint=mv(ry(poles),EZ)
    knees=mid+extent[:,None]*unit(hint-u*dot(hint,u)[...,None])
    clear=np.minimum(segment_space(arm,fore,hip,knees),segment_space(fore,hand,hip,knees))
    low=segment_space(fore,hand,knees,foot)
    hands=np.minimum(segment_space(hand,point,hip,knees),segment_space(hand,point,knees,foot))
    near=length(knees-other)
    missing=np.maximum.reduce([.094-clear,.081-low,.096-hands,.169-near,np.zeros_like(clear)])
    # Normal direction, distance between thighs and consistency with
    # the loaded foot matter more than a small residual mesh overlap.
    cost=1.21*missing.max(1)**2+7.42*(missing**2).mean(1)
    cost+=.00131*(delta[:,0]**2)+.00067*((poles-yaw0)**2).mean(1)
    k=int(np.argmin(cost));a.poleChange=delta[k,0]
    f['pole']=poles[k]
    solve_legs(SimpleNamespace(root=root,h=a.zero),a.feet,r)

