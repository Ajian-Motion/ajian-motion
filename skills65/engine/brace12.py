"""Bilateral load support on AC02. Solve the arm in the frame of a flat
contact surface. Both hands share rigid object motion, with free wrist
rotation in the plane and a continuous preferred elbow around the ribs."""
from grip12 import *
@lru_cache(maxsize=2)
def support_plane(sign):
    prefix=str(wrist(sign))
    with np.load(model_folder()/'I3/flats.npz',allow_pickle=False)as z:
        return SimpleNamespace(**{k:z[prefix+k]for k in ('digits','spread','frame','origin')})
def flat_palm(s,direction,normal):
    d=unit(perpendicular(direction,normal))
    return basis_xz(d,normal)@support_plane(s).frame.T
def mesh_point(root,r,s):
    j=wrist(s)
    return estimate(root,r,j)+mv(r[j],support_plane(s).origin)
def brace_goal(r,root,s,center,orientation,width,free=.0,reach=.0,support=.0):
    """Fix the preferred lateral depth of each elbow. Solve the other
    two degrees of freedom by the cosine rule in the sagittal plane.
    Near extension spend the elbow excursion before the grip or wrist."""
    j=wrist(s)-2
    sh=estimate(root,r,j)
    shape=support_plane(s)
    a,b=length(L[j+1]),length(L[j+2])
    plane=shape.frame
    dx,_,dz=plane.T@shape.origin
    rot=orientation
    side=mv(rot,EX)*s
    inward=-side
    target=center+side*np.broadcast_to(.5*width+free,len(sh))[:,None]
    diff=mv(tr(rot),target-sh)
    lat=diff[:,0]*s+dz
    # Allow a soft inward wrist turn but not elbow popping. As the hands
    # are spread before an embrace they can move outside the elbows.
    pole=.048+.006*s*np.sin(1.3*support)+.012*support-.055*ease(lat,.118,.246)
    pole=limit(pole-.13*free,-.046,.071,.006)
    sa=limit(lat+pole,-.095,.168,.008)
    sb=sa-lat
    # If the task is far relative to arm length, let both segments
    # contribute instead of artificially holding the elbow out.
    depth=np.hypot(diff[:,1],diff[:,2])
    ext=ease(np.hypot(depth,lat),a+b+dx-.099,a+b+dx+.003)
    sa=mix(sa,lat*.513,ext*.95)
    sa=limit(sa,-.099,.175,.005)
    sb=sa-lat
    rad1=np.sqrt(np.maximum(.006,a*a-sa*sa))
    rad2=np.sqrt(np.maximum(.006,b*b-sb*sb))
    rad3=rad2+dx
    # Keep the flexion velocity finite at the reach limit.
    high=np.sqrt((rad1+rad3)**2-2*rad1*rad3*(1.-np.cos(.227+.046*support)))
    low=np.sqrt(rad1**2+rad3**2+2*rad1*rad3*np.cos(2.36))
    t=limit(depth,low,high,.0097)
    q=(rad1*rad1+t*t-rad3*rad3)/(2.*t)
    phi=np.arccos((q/rad1).clip(-1.,1.))
    sagittal=np.unwrap(np.arctan2(diff[:,2],-diff[:,1]))
    au=sagittal-phi
    al=sagittal+np.arcsin((np.sin(phi)*rad1/rad3).clip(-1.,1.))
    long=V(sa*0.,-np.cos(al),np.sin(al))
    up=mv(rot,V(sa*s,-rad1*np.cos(au),rad1*np.sin(au)))/a
    down=mv(rot,V(-sb*s,-rad2*np.cos(al),rad2*np.sin(al)))/b
    hand=flat_palm(s,mv(rot,long),inward)
    hand=wrist_cap(s,down,hand,.366,.399,.262)
    return SimpleNamespace(up=up,fore=down,hand=hand,tip=target,elbow=sh+up*a,
               guide=al,span=t,radius=depth,ext=ext,lat=sa)
def hold_side(a,s,center,orientation,width,free,on,brace,load,soft=.02):
    r=a.r;hz=a.hz;root=a.root
    solution=brace_goal(r,root,s,center,orientation,width,free,on,load)
    saved=r.copy()
    muscle_arm(r,s,solution.up,solution.fore,solution.hand,on,hz,soft)
    shape_transition(r,s,support_plane(s),saved,on,brace)
    solution.point=mesh_point(root,r,s)
    solution.delta=length(solution.point-solution.tip)
    return solution
