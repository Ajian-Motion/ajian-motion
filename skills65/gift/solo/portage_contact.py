"""Synthesize a lightweight portable timber frame with a high and a low grip.
Local Y goes along a rung and Z along a rail. Both grip sites belong to
one transform so the frame cannot stretch or lag behind one wrist.
"""
from portage import *
from am import Rigid
from assembly import rod,loop,INK,GOLD,OAK,BARK,PINE,SAND
def prop_parts(c):
    parts=[]
    a=c.length/2;h=c.rise/2;k=c.offset/2
    def rail(u,v,r,col):
        parts.append(rod([.0,*u],[.0,*v],r,col,18))
    for j,y in enumerate([-h,h+.097]):
        rail((y,-a),(y,a),.0178,OAK)
        for s in (-1,1):
            rail((y,s*(a-.059)),(y,s*(a+.003)),.0196,PINE)
            rail((y,s*(a-.074)),(y,s*(a-.066)),.01872,GOLD)
    # Keep crossings away from the gripping fingers.
    ticks=[k]
    x=k
    while x-.29>-a+.083:
        x-=.29
        if abs(x+k)>.082:ticks.append(x)
    x=k
    while x+.29<a-.083:
        x+=.29;ticks.append(x)
    for z in ticks:
        rail((-h,z),(h+.097,z),.0133,BARK)
        for y in (-h,h+.097):
            rail((y-.019,z),(y+.019,z),.0172,BARK)
    rail((h-.068,k),(h+.063,k),.0168,PINE)
    rail((-h,-k-.064),(-h,-k+.064),.0192,PINE)
    return parts
def axis(u,amount):
    d=u.state;c=u.c
    # Preserve the angle between the two contact points and a measured
    # marker direction without assuming the original geometry was identical.
    line=unit(mv(u.B,d.bar))
    across=unit(mv(u.B,d.vertical))
    across=unit(across-line*dot(line,across)[:,None])
    distance=np.hypot(c.rise,c.offset)
    fore=unit(line*(c.offset/distance)+across*(c.rise/distance))
    up=unit(line*(c.rise/distance)-across*(c.offset/distance))
    # Bound tilt of very long objects. The gaze does not drag the frame.
    base=unit(mv(u.B,[.213*c.high,-.041,.947]))
    weight=np.clip(amount-.145*(c.length-1.463),.49,.994)
    forward=unit(smooth(weight*fore+(1.-weight)*base,.047*HZ))
    y=unit(weight*up+(1.-weight)*EY)
    N=unit(cross(y,forward));H=unit(cross(forward,N))
    return np.stack((N,H,forward),2)
def position(a,u,R):
    s=u.c.high;n=u.n;d=u.state
    sh={-1:a.at(7),1:a.at(33)}
    desired={}
    longitudinal=R[:,:,2]
    for i,hand in enumerate((-1,1)):
        # Convert normalized grip vectors to the public skeleton arm scale.
        desired[hand]=sh[hand]+mv(u.B,d.grip[:,i])*float(length(L[8])+length(L[9]))
    center=.5*(desired[-s]+desired[s])
    point=mv(R,[.0,u.c.rise*.5,u.c.offset*.5])
    normal=R[:,:,0]*s
    cap=np.stack([dot(a.at(j),normal)-m for j,m in [(1,.138),(2,.122),(3,.135),(4,.103),(5,.107)]])
    bone=sh[-s]
    cap=np.minimum(cap.min(0),dot(bone,normal)-.059)
    local=center.copy()
    for k in range(7):
        for sign in (s,-s):
            offset=point if sign==s else -point
            v=local+offset-sh[sign]
            strength=.432 if sign==s else .451
            extra=.008*np.logaddexp(.0,(length(v)-strength)/.008)
            local-=unit(v)*(.853*extra)[:,None]
        gap=dot(local,normal)-cap
        local-=normal*(.006*np.logaddexp(0.,gap/.006))[:,None]
        # Stay close to the predicted centre when task geometry leaves room.
        local=.039*center+.961*local
    return smooth(local,.026*HZ)
def grasp(a,u):
    c=u.c;s=c.high
    R=axis(u,c.guide)
    center=position(a,u,R)
    frame=Rigid(center,R)
    for j,sign in enumerate((-1,1)):
        high=(s==sign)
        z=1 if high else -1
        site=[0.,z*.5*c.rise,z*.5*c.offset]
        d=u.state
        # Project hand normals onto the plane perpendicular to the new handle.
        pole=unit(mv(u.B,d.upper[:,j]))
        full=unit(mv(u.B,d.normal[:,j]))
        anchor=frame.point(site);start=a.at(7 if sign<0 else 33)
        ray=unit(anchor-start)
        elbow=pole-dot(ray,pole)[:,None]*ray
        natural=mv(u.B,[sign*.519,-.649,-.296])
        guide=unit(smooth(elbow+.195*natural,.036*HZ))
        axis_global=R[:,:,1 if high else 2]
        alt=mv(R,[-s*.418,0.,-1.]) if high else mv(R,[s,.427,0.])
        normal=unit(full+.31*alt)
        a.hold(sign,anchor,on=1.,close=.96,kind='shaft',radius=.0178 if high else .0192,
             axis=axis_global,inward=normal,pole=guide,axis_mode='power',name='高位握竖杆' if high else '低位握横杆')
    return frame
