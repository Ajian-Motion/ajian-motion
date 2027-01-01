"""Response of arms leaving a support. Delay the free arm more than the
pushing arm, while leaving the pressure phase and hand shape intact."""
from kin12 import *
from arm_margin13 import reserve
from scipy.interpolate import CubicSpline
def after_release(x,a,weight):
    if weight<=.0:return x
    t=a.t-a.landing
    v=ease(a.catchV,2.12,3.82)
    hold=a.p.left
    source=x.copy()
    # Input uses continuous quaternion hemispheres. Project the same arm
    # slightly backward on its own time axis. No matching to another clip.
    for j in (7,33):
        main=(j==7)==hold
        free=not main and a.mode!='double'
        open_side=.9 if free else .33 if not main else 0.
        coast=(.021+.013*v+.038*open_side)
        onset=-.212 if free else -.127 if not main else -.106
        blend=smoother(t,onset,onset+.176)*(1.-smoother(t,.67,1.124))
        # While the shoulder prepares, keep inertia in the forearm for
        # longer. Pass into relaxed balance, not another full sprint swing.
        near=smoother(t,onset-.012,.039)*(1.-smoother(t,.205,.778))
        for k in (j,j+1):
            elbow=k-j
            a0=3+4*index[k]
            old=x[:,a0:a0+4]
            sent=CubicSpline(t,old)(t-near*(coast+.008*elbow))
            sigma=.064+.025*v+.007*elbow+.009*open_side
            delayed=unit(smooth(sent,a.hz*sigma))
            w=(.75+.208*v)*weight*blend
            delayed=np.where((dot(delayed,old)<0)[:,None],-delayed,delayed)
            source[:,a0:a0+4]=unit(old+(delayed-old)*w[:,None])
    return reserve(fixq(source),t,smoother(t,-.057,.087)*(1.-smoother(t,.815,1.022)),.099)
