"""I8 | Use forearm-local wrist motion across the entire reach.
The relative hand bend follows the solved forearm even where the hand
quaternion goes past the sign boundary of an absolute world rotation.
"""
from delivery13 import *

def merge_arm(pre,trial,info,side,h,soften_transition=.0):
    w=info.hand
    # The actual effort is already included in the muscle solve. This
    # narrow ribbon protects unmodified gait where effort is zero.
    gate=smoother(info.flex,.0,.134)
    own=tr(pre[w-1])@pre[w]
    desired=tr(trial[w-1])@trial[w]
    hand=blend(own,desired,gate)
    result={}
    for j in (w-2,w-1):
        merged=blend(pre[j],trial[j],gate)
        if soften_transition>.0:
            merged=combine_rot(merged,soften(merged,h*soften_transition),gate)
        result[j]=merged
    result[w]=result[w-1]@hand
    return result

def apply_arm(a,f,info,soften_transition=.0):
    s=f.s;pre=a.r.copy();target=pre.copy()
    g=f.incoming
    muscle_arm(target,s,info.upper,info.fore,info.rotation,info.flex,a.hz,soft=.033-.009*g.run)
    parts=merge_arm(pre,target,info,s,a.hz,soften_transition)
    for j,r in parts.items():a.r[j]=r
    shape_transition(a.r,s,info.shape,pre,info.flex,info.close)
    info.actual=holding_point(a.r,a.root,s,info.shape)
    info.axis=mv(a.r[info.hand],info.shape.axis)
    return info
def keep_joint(a,f,net):
    f.command=grip_trajectory(a,f,net)
    if f.command is not None:return apply_arm(a,f,f.command)

def move(q,debug=False,*,models=None):
    return show_delivery(q,debug,models=models,driver=keep_joint)
