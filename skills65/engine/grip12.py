"""AC02 hand frames. All positions are from analytic goals or FK.
No world-wide motion templates. Finger shape comes from neutral mesh
calibration. Axes are character-right +X, up +Y, forward +Z."""
from reach12 import *
from kin12 import mat
@lru_cache(1)
def hand_bank():
    with np.load(model_folder()/'I1/hands.npz',allow_pickle=False)as z:return dict(z)
def interpolate_profile(q,x,table):
    u=np.asarray(q)
    cell=np.clip(np.searchsorted(x,u)-1,0,len(x)-2)
    d=np.clip((u-x[cell])/(x[cell+1]-x[cell]),.0,1.)
    if table.ndim>2:d=d[...,None]
    return table[cell]+(table[cell+1]-table[cell])*d[...,None]
def shape_at(sign,kind,radius,tilt):
    base=hand_bank()
    lab=str(wrist(sign))+'-'
    radius=float(np.clip(radius,.026,.046))
    values=interpolate_profile(radius,base[lab+'r'],base[lab+'cup'])
    tilt=np.asarray(tilt)
    if kind=='shaft':
        grip=interpolate_profile(tilt,base[lab+'shaft-tilt'],base[lab+'shaft'])
        spread=np.broadcast_to(interpolate_profile(.0,base[lab+'tilt'],values)[51:],grip.shape[:-1]+(45,))
    elif kind=='fruit':
        grip=interpolate_profile(radius,base[lab+'r'],base[lab+'fruit'])
        grip=np.broadcast_to(grip,tilt.shape+(len(grip),))
        spread=np.broadcast_to(interpolate_profile(.0,base[lab+'tilt'],values)[51:],tilt.shape+(45,))
    elif kind=='vessel':
        row=interpolate_profile(tilt,base[lab+'tilt'],values)
        grip=row[...,:51];spread=row[...,51:]
    else:raise ValueError(kind)
    return SimpleNamespace(origin=grip[...,:3],axis=unit(grip[...,3:6]),
        digits=grip[...,6:].reshape(tilt.shape+(15,3)),spread=spread.reshape(tilt.shape+(15,3)))
def around(normal,axis):
    # The long direction of the fingers on the radial side of the object
    # is perpendicular to both the inward palm vector and cylinder.
    y,normal=np.broadcast_arrays(unit(axis),normal)
    t=unit(cross(y,normal))
    return np.stack([t,y,cross(t,y)],axis=-1)
def align_shape(sign,shape,direction,inward):
    palm=hand_bank()[str(wrist(sign))+'-basis'][:,2]
    return around(inward,direction)@tr(around(palm,shape.axis))
def orient_grip(sign,kind,radius,tilt,direction,inward):
    profile=shape_at(sign,kind,radius,tilt)
    return profile,align_shape(sign,profile,direction,inward)
def shaped_fingers(r,sign,shape,active,grip):
    w=wrist(sign)
    old=np.stack([tr(r[par[k]])@r[k]for k in range(w+1,w+16)],1)
    # Relative rotations maintain the kinematic chain when changing
    # between an unoccupied hand, the approach aperture and a closed grasp.
    alpha=np.asarray(grip)
    if alpha.ndim<2:alpha=alpha[...,None]
    elif alpha.shape[-1]==5:alpha=np.repeat(alpha,3,axis=-1)
    close=shape.spread+(shape.digits-shape.spread)*alpha[...,None]
    update=blend(old,expv(close),np.asarray(active)[:,None])
    for i in range(15):
        k=w+1+i
        r[k]=r[par[k]]@update[:,i]
def muscle_arm(r,sign,up,fore,hand,wgt,hz,soft=.028):
    """Smooth swing, elbow roll and hand in their local frames, preserving
    the wrist bend during very different incoming swing orientations."""
    j=wrist(sign)-2;w=j+2
    prev=r[j:j+3] if isinstance(r,list)else [r[k]for k in (j,j+1,w)]
    arm=align(unit(mv(prev[0],L[j+1])),up)@prev[0]
    lower=align(unit(mv(prev[1],L[w])),fore)@prev[1]
    matched=align(unit(mv(hand,L[w])),fore)@hand
    fn=matched
    own=tr(prev[1])@prev[2]
    new=tr(fn)@hand
    t=combine_rot(own,new,wgt)
    # Preserve elbow smoothness near a straight reach. Move the hand with
    # its forearm during a twist instead of easing it separately in space.
    upper=soften(combine_rot(prev[0],arm,wgt),hz*soft)
    low=soften(combine_rot(prev[1],fn,wgt),hz*(soft+.002))
    axis=unit(mv(low,L[w]))
    r[j]=upper;r[j+1]=low
    r[w]=wrist_cap(sign,axis,low@soften(t,hz*(soft+.005)),.391,.448,.215)
def bend_pose(r,root,s,goal,rotation,guide,shape,on,hz,bend=.218,soft=.021):
    j=wrist(s)-2
    start=estimate(root,r,j)
    init=rotation
    for _ in range(4):
        dest=goal-mv(rotation,shape.origin)
        upper,fore,elbow,tip=aim_joint(start,dest,guide,s,straight=bend,fold=2.385,fade=.013)
        rotation=wrist_cap(s,fore,init,.382,.427,.206)
    muscle_arm(r,s,upper,fore,rotation,on,hz,soft)
    w=wrist(s)
    obj=estimate(root,r,w)+mv(r[w],shape.origin)
    return SimpleNamespace(point=obj,delta=length(goal-obj),tip=tip,elbow=elbow,hand=rotation,axis=mv(r[w],shape.axis))
def holding_point(r,root,side,shape):
    j=wrist(side)
    return estimate(root,r,j)+mv(r[j],shape.origin)
def shape_transition(r,sign,shape,old,active,grip):
    # The original digit orientations must be relative to the old hand,
    # including at the first node of each chain.
    w=wrist(sign)
    for j in range(w+1,w+16):r[j]=r[par[j]]@tr(old[par[j]])@old[j]
    shaped_fingers(r,sign,shape,active,grip)

