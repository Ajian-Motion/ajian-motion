"""Split trunk inclination and counterrotation across the pelvis and spine.
The observed motion gives the shoulder and pelvis axes, not joint limits.
"""
from spade import *
from spade_support import legs
def align_up(up,side):
    U=unit(up);Z=unit(cross(side,U))
    return np.stack([cross(U,Z),U,Z],axis=-1)
def line(v,scale):
    d=np.arctan2(length(v[:,[0,2]]),v[:,1])
    theta=np.unwrap(np.arctan2(v[:,0],v[:,2]))
    return mv(ry(theta)@xyz(scale*d,.0,.0),EY)
def shape(u):
    c=u.c;b=u.fit
    coeff=b.get('lean',.822)
    # The avatar has relatively short arms and legs. Blend the measured
    # trunk inclination with increased knee support.
    steep=u.axis
    axis=line(steep,coeff)
    hip=u.hip.copy();hip[:,1]*=.614
    clav=u.clav.copy();clav[:,1]*=.74
    root=u.get('root')*LEG
    lift=u.inputs[:,1]
    root[:,1]=.077+root[:,1]-b.get('lower',.017)
    root[:,2]+=u.motion
    root[:,0]*=b.get('lateral',.771)
    root[:,2]=u.motion+(root[:,2]-u.motion)*b.get('forward',.876)
    r={k:np.broadcast_to(ID,(u.n,3,3))for k in [0,*ids]}
    r[1]=align_up(line(steep,coeff*.665),hip)
    r[2]=align_up(line(steep,coeff*1.04),.4*hip+.6*clav)
    r[3]=align_up(line(steep,coeff*1.18),clav)
    for j,s in [(6,-1),(32,1)]:
        r[j]=r[3]@xyz(.0,-s*(.211 if s<0 else .094),.045*s)
    centre=mv(r[1],L[2])+mv(r[2],L[3])+mv(r[3],(L[6]+L[32])*.5)+.5*(mv(r[6],L[7])+mv(r[32],L[33]))
    turn=align(centre,axis)
    for k in (1,2,3,6,32):r[k]=turn@r[k]
    head=unit(u.get('head'))
    r[4]=align_up(line(head,.813),clav)
    # Gaze is a design decision. Lead the scoop and then track the side.
    focus=np.interp(u.t+.145,u.t,u.get('direction'))
    pitch=u.get('pitch')
    gaze=.38*u.yaw+.56*focus
    r[5]=ry(gaze)@xyz(.165+.456*pitch,.0,.034*np.sin(gaze))
    a=Actor(from_world(root,r))
    a.heading=u.hip_yaw;a.travel_yaw=a.heading.copy()
    legs(a,u)
    return a
