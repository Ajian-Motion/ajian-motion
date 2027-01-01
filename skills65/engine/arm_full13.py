"""A hand already carrying a bottle uses the same grasp solver as a
newly picked-up one. The shoulder follows an opposite-side reach.
"""
from relative_hand13 import *

def occupied_hand(a,s,net):
    pace=float(ease(np.median(a.v),1.7,3.621))
    task=NS(item=Parcel(kind='bottle',radius=.033,size=.177),s=s,incoming=NS(run=pace))
    level=held_center(a,task,net)
    j=wrist(s)-2;ref=tr(a.axes)
    snap=estimate(a.root,a.r,j)-a.root
    unladen=a.body[j]-a.body[1]
    change=mv(ref,snap-unladen)
    delta=smooth(change,.066*a.hz)
    # On a deep reach the other shoulder moves considerably closer to
    # a hip. Bring the bottle forward with it to avoid folding the wrist.
    shift=V(.59*delta[:,0],.566*delta[:,1],.725*delta[:,2])
    front=mv(ref,level.center-a.root)+shift
    front[:,0]=s*np.maximum(.168,s*front[:,0])
    goal=a.root+mv(a.axes,front)
    strength=a.zero+1.
    rest=NS(strong=a.zero,load=a.zero)
    v=unit(V(.284+.082*level.step+level.ex*5.54,-.751+4.28*level.elbow,-.752+.05*level.step+level.ez*5.276))
    pole=mv(a.axes,v*V(s,1.,1.))
    info=grasp_directions(a,task,goal,level.yaw,level.tip,pole,[rest],
                        strength,strength,strength,strength,level)
    apply_arm(a,task,info,.033)
    a.carryProfile=info.shape;a.bottle=info.actual;a.loadInfo=info
