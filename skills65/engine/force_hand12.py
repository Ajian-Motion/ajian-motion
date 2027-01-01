"""Generic moving-hand solver. The target, palm half-space and bar axis
come from the task. Limit local wrist angles and move the arm in the same
orientation branch before and after contact with a partly occupied hand."""
from brace12 import *
from pass_by12 import track_blend
def rot_arm(s,root,r,goal,up,fore,hand,profile,blend0,grip0,center,hz,
         caps=(.384,.431,.224),soft=.029):
    k=wrist(s);ref=r.copy()
    upper=r[k-2];lower=r[k-1];prev=r[k]
    want=align(unit(mv(upper,L[k-1])),up)@upper
    target=align(unit(mv(hand,L[k])),fore)@hand
    # Bound the correction at each joint in the local tangent frame.
    # Interpolate the axial roll consistently across both sides of the grip.
    blend0=np.asarray(blend0)
    hi=track_blend(upper,want,blend0,center)
    lo=track_blend(lower,target,blend0,center)
    a=combine_rot(tr(lower)@prev,tr(target)@hand,blend0)
    r[k-2]=soften(hi,hz*soft)
    r[k-1]=soften(lo,hz*(soft+.002))
    f=unit(mv(r[k-1],L[k]))
    r[k]=wrist_cap(s,f,r[k-1]@soften(a,hz*(soft+.006)),*caps)
    shape_transition(r,s,profile,ref,blend0,grip0)
    actual=holding_point(r,root,s,profile)
    return SimpleNamespace(point=actual,tip=goal,hand=r[k],elbow=estimate(root,r,k-1),
           delta=length(actual-goal),fore=f,w=blend0,grip=grip0,profile=profile)
def bar_pose(s,root,r,goal,axis,inward,pole,on,grasp,at,hz,straight=.21,soft=.029,tilt=None,
             pitch=.404,extend=.416,side=.218):
    """Power grip about an arbitrarily moving cylinder. The signed bar
    axis points toward the thumb, the pressure normal faces the bar."""
    k=wrist(s);start=estimate(root,r,k-2);hz=float(hz)
    bar=unit(axis)
    approx=unit(goal-start)
    free=tilt is None
    if free:tilt=np.arcsin(dot(approx,bar).clip(-.56,.56))
    tilt=np.broadcast_to(tilt,len(root))
    caps=(pitch,extend,side)
    def prepare(t):
        q=shape_at(s,'shaft',.026,t)
        u=align_shape(s,q,bar,inward)
        return q,u
    profile,ideal=prepare(tilt)
    hand=ideal
    for i in range(6):
        target=goal-mv(hand,profile.origin)
        up,fore,elbow,end=aim_joint(start,target,pole,s,straight=straight,fold=2.327,fade=.019)
        if free and i<4:
            tilt=limit(mix(tilt,np.arcsin(dot(fore,bar).clip(-.835,.835)),.651),-.742,.742,.062)
            profile,ideal=prepare(smooth(tilt,hz*.041))
        hand=wrist_cap(s,fore,ideal,*caps)
    v=rot_arm(s,root,r,goal,up,fore,hand,profile,on,grasp,at,hz,caps,soft)
    v.angle=angle(mv(v.hand,profile.axis),bar)
    return v
def push_pose(s,root,r,goal,normal,forward,pole,on,close,at,hz,straight=.239,soft=.03,
              caps=(.429,.653,.275),slide=True):
    """A plane can be contacted by the palm heel while the fingers
    relax. Use the calibrated plane, only lifting the task normal on
    constrained reaches. Avoid paying all of the reach with wrist bend."""
    n=unit(normal)
    k=wrist(s);start=estimate(root,r,k-2)
    basis=support_plane(s)
    profile=SimpleNamespace(**vars(basis))
    ideal=flat_palm(s,forward,n)
    if slide:
        profile.origin=.029*basis.frame[:,0]+.033*basis.frame[:,2]
    hand=ideal
    for i in range(7):
        gap=mv(hand,profile.origin)
        target=goal-gap
        up,fore,elbow,end=aim_joint(start,target,pole,s,straight=straight,fold=2.327,fade=.011)
        hand=wrist_cap(s,fore,ideal,*caps)
        if slide:
            # The central heel transmits force. The fingers can make a
            # loose forward contact but do not pass through the plate.
            relative=mv(tr(hand),n)
            v=mv(basis.frame.T,relative)
            width=.025*np.sqrt(v[:,1]**2+.002)
            allowance=.071*limit(v[:,0],.0,1.,.023)+width
            contact=.029*basis.frame[:,0]+.033*basis.frame[:,2]
            profile.origin=contact+relative*allowance[:,None]
    v=rot_arm(s,root,r,goal,up,fore,hand,profile,on,close,at,hz,caps,soft)
    v.angle=angle(mv(v.hand,profile.frame[:,2]),n)
    return v

