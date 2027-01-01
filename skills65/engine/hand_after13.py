"""Release a two-handed grasp into the swing of a departing arm.
An elbow preference changes the angle across the upper and lower arms.
The hand and fingers keep the local shape already computed for release.
"""
from rebound_elbow13 import *
from brace12 import estimate,wrist,limit,perpendicular,combine
def turn_out(a,net=None,blend=.87,contribution=.0,lift=.0,side=.0,fixed=False,decay=1.):
    if not (a.put or a.give):return
    t=a.t;h=a.hz;u=(t-a.u)*a.fast
    p=a.p;r=a.r;touch=int(np.argmin(abs(u)))
    level=float(a.itemCenter[touch,1])
    d=mv(ry(-a.h[touch]),a.itemCenter[touch]-a.root[touch])
    ground=1.-ease(level,.363,.83)
    rest=1.-.391*ground
    pace=p.leave_speed if p.walk_off else .0
    # Chest-forward projects to (almost) zero in a deep bend. Use the
    # transverse axis to avoid a 180 degree reversal of the hinge.
    across=mv(r[3],EX)
    ahead=ry(atan_h(across))
    pulse=smoother(u,.018,.286)*(1.-smoother(u,.309,.691))
    for s in (-1,1):
        j=wrist(s)
        high=estimate(a.root,r,j-2)
        elbow=estimate(a.root,r,j-1)
        lower=estimate(a.root,r,j)
        arm=unit(elbow-high);fore=unit(lower-elbow)
        theta=angle(arm,fore)
        initial=theta[touch]/RAD
        if fixed:
            # An analytic free-arm relaxation including a short recoil.
            preferred=mix(initial+u*.0,21.+3.*ground,smoother(u,.04,.704))
        else:
            preferred=response(float(initial),level,d[2],a.lean[touch]/RAD,pace,u,net)
        recoil=lift*(1.-.39*ease(initial,74.,125.))*rest
        preferred+=recoil*pulse
        # Elbows return at slightly different times depending on the
        # finishing side. No noise is injected into the wrist.
        off=.016*s*a.left
        amount=smoother(u,.0,.147+off)*(1.-smoother(u,.436*decay,.829*decay+off))
        measure=theta/RAD
        corr=preferred-measure
        # More flexion remains possible, rather than forcing large
        # existing bends to straighten ahead of the body.
        corr=np.maximum(corr,contribution*corr)
        delta=smooth(corr,.029*h)
        delta=limit(delta,-26.,53.,.8)*RAD*amount*blend
        # Use the previous anatomical bend plane when nearly straight.
        axis=unit(cross(arm,fore))
        drift=mv(ahead,V(.0*u-1.,.0*u,.0*u))
        projection=unit(perpendicular(drift,arm))
        correction=ease(measure,6.,23.)*ease(dot(axis,projection),-.431,.112)
        axis=combine(projection,axis,correction)
        axis=smooth(axis,.046*h)
        axis=axis/np.maximum(length(axis),.68)[:,None]
        part=.368+.047*ground
        target=expv(axis*(delta*(1.-part))[:,None])
        upper=expv(axis*(-part*delta)[:,None])
        shift=unit(mv(ahead,EZ))
        swing=expv(shift*(side*s*rest*amount*pulse)[:,None])
        r[j-2]=swing@upper@r[j-2]
        for k in range(j-1,j+16):
            r[k]=swing@target@r[k]
    return a
