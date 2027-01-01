"""Common interaction primitives for AC02. Controls work with the palm,
rather than treating the wrist origin as a contact point. Positions are
metres. Angular inputs are radians. All arrays use time dimension first."""
from action12 import *
from kin12 import frame,ID
def perpendicular(v,d):
    return v-dot(v,d)[...,None]*d
def safeaxis(v,d,side):
    a=perpendicular(v,d)
    b=perpendicular(np.broadcast_to(side,d.shape),d)
    w=1.-ease(length(a),.075,.31)
    return unit(a+b*w[...,None]*.46)
def basis_xz(main,normal):
    u=unit(main);v=unit(cross(normal,u));w=unit(cross(u,v))
    return np.stack([u,v,w],axis=-1)
def palm_frame(s):
    w=9 if s<0 else 35
    # On AC02 the thumb is the last chain. The four MCP markers form
    # the distal line of the palm. Mirror anatomical sides independently.
    mid=np.mean([L[w+i] for i in (1,4,7,10)],axis=0)
    u=unit(mid)
    # The palm normal is determined by the thumb side, not by arbitrary
    # local Euler coordinates on the bone. It differs between the arms.
    f=L[w+13]
    finger=L[w+1]-L[w+10]
    forethumb=perpendicular(f,u)
    if dot(forethumb,finger)<0:finger=-finger
    radial=unit(.082*forethumb+perpendicular(finger,u))
    normal=s*unit(cross(u,radial))
    return basis_xz(u,normal),mid
def hand_orientation(s,fingers_axis,palm_axis):
    local,mid=palm_frame(s)
    return basis_xz(fingers_axis,palm_axis)@local.T
def palm_directions(s,hand):
    local,mid=palm_frame(s)
    return mv(hand,local[:,0]),mv(hand,local[:,2])
def center_shift(s,hand,part=.571,pad=.015):
    b,mid=palm_frame(s)
    return mv(hand,part*mid+pad*b[:,2])
def joint_offset(r,bone):
    """Offset from pelvis to the requested joint. Parent rotations are world.""" 
    total=0.
    i=bone
    while i>1:
        j=par[i];total=total+mv(r[j],L[i]);i=j
    return total
def aim_joint(shoulder,wrist,guide,s,straight=.155,fold=2.395,fade=.017):
    # Two segment solve. Guide is an approximate upper arm vector in
    # world space, which can retain pole continuity near full extension.
    j=7 if s<0 else 33
    a=length(L[j+1]);b=length(L[j+2])
    v=wrist-shoulder
    d=unit(v);span=length(v)
    elbowplane=safeaxis(guide,d,EX*s+.342*EY-.215*EZ)
    lower=np.sqrt(a*a+b*b+2*a*b*np.cos(fold))
    high=np.sqrt(a*a+b*b+2*a*b*np.cos(straight))
    reach=limit(span,lower,high,fade)
    gap=(a*a-b*b+reach**2)/(2.*reach)
    radius=np.sqrt(np.maximum(.00023,a*a-gap*gap))
    elbow=shoulder+d*gap[:,None]+elbowplane*radius[:,None]
    tip=shoulder+reach[:,None]*d
    return unit(elbow-shoulder),unit(tip-elbow),elbow,tip
def wrist_cap(s,lower,hand,flexion,extension,deviate):
    # Rotate the whole hand towards a grip-friendly forearm angle.
    # Respect the asymmetry of dorsiflexion/flexion, and keep deviation
    # low. Move the elbow instead of paying an arbitrary 90° lateral bend.
    long,normal=palm_directions(s,hand)
    thumb=s*unit(cross(normal,long))
    # Express the forearm in the palm frame. A positive extension means
    # the fingers are drawn towards the back of the wrist relative to it.
    along=dot(lower,long)
    tilt=np.arctan2(dot(lower,normal),np.maximum(.041,along))
    side=np.arctan2(dot(lower,thumb),np.maximum(.041,along))
    pitch=limit(tilt,-flexion,extension,.039)
    abduct=limit(side,-deviate,deviate,.034)
    # The radial component is measured from the same projected baseline.
    # Limit *combined* extremes too. Apply correction without a roll jump.
    look=unit(long+normal*np.tan(pitch)[:,None]+thumb*np.tan(abduct)[:,None])
    from kin12 import align
    delta=align(look,lower)
    return delta@hand
def contact_arm(root,r,s,palm_point,hand,guide,weight,hz,flexion=.48,extension=.612,deviate=.284,
                part=.584,pad=.015,bend=.202,fade=.014,relative_hand=False):
    j=7 if s<0 else 33
    shoulder=root+joint_offset(r,j)
    prior=[r[b]for b in (j,j+1,j+2)]
    init=hand
    for i in range(3):
        wrist=palm_point-center_shift(s,hand,part,pad)
        up,down,elbow,tip=aim_joint(shoulder,wrist,guide,s,straight=bend,fade=fade)
        hand=wrist_cap(s,down,init,flexion,extension,deviate)
    # Split twist between upper and lower segments when building roll.
    # Construct orientation using a continuous bend plane and palm.
    from kin12 import align
    q=align(unit(mv(prior[0],L[j+1])),up)@prior[0]
    f=align(unit(mv(prior[1],L[j+2])),down)@prior[1]
    # Longitudinal orientation of the forearm can absorb hand pronation.
    # Matched swing on the lower arm preserves its pointing direction.
    lower_like_hand=align(unit(mv(hand,L[j+2])),down)@hand
    f=combine_rot(f,lower_like_hand,.812)
    for ix,c0 in enumerate((q,f,hand)):
        if relative_hand and ix==2:
            # In a transition from free swing to an overhead grip the two
            # world rotations can otherwise take opposite half turns.
            a=tr(prior[1])@prior[2]
            b=tr(f)@hand
            r[j+2]=r[j+1]@combine_rot(a,b,weight)
        else:r[j+ix]=combine_rot(prior[ix],c0,weight)
    return dict(j=j,shoulder=shoulder,elbow=elbow,tip=tip,contact=tip+center_shift(s,hand,part,pad),
        goal=palm_point,weight=weight,up=up,down=down)

