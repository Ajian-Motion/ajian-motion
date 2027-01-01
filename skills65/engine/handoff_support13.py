"""Restore the base ball-of-foot track during a change of intention.
Both endpoints already share a contact plan. Intermediate rotations on
their own do not preserve the nonlinear distance from hip to toe.
"""
from kin12 import *
from feet12 import bend_chain

def keep_support(a,at,width):
    if not a.changed:return a
    clock=a.t
    mix_zone=(clock>at)&(clock<at+width)
    if not np.any(mix_zone):return a
    r=a.r
    for j in (69,83):
        hip=a.root+mv(r[1],L[j])
        knee=hip+mv(r[j],L[j+1])
        foot=knee+mv(r[j+1],L[j+2])
        ankle=a.body[j+3]-mv(r[j+2],L[j+3])
        diff=length(ankle-foot)
        if np.max(diff[mix_zone])<.00014:continue
        # Follow only the existing bend. Near a fully extended leg,
        # retaining a fraction of a millimetre is safer than a pole flip.
        along=unit(ankle-hip)
        lever=knee-hip
        projected=lever-along*dot(lever,along)[:,None]
        weight=ease(length(projected),.003,.024)*ease(diff,.000037,.000315)*mix_zone
        active=weight>.0001
        if not np.any(active):continue
        pole=projected[active]
        k,d=bend_chain(hip[active],ankle[active],pole,length(L[j+1]),length(L[j+2]))
        for i,orig,dest in [(j,lever[active],k-hip[active]),(j+1,(foot-knee)[active],d-k)]:
            shift=align(orig,dest)
            delta=rotvec(shift)
            safe=np.minimum(1.,.208/np.maximum(.001,length(delta)))
            old=r[i][active]
            r[i]=r[i].copy()
            r[i][active]=expv(delta*(weight[active]*safe)[:,None])@old
    return a
