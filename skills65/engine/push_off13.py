"""Free-toe clearance on a curve, and a staggered elbow release.
The scored 12.4 trial remains reproducible separately using bank_lift13.
"""
from bank_lift13 import *
from feet12 import rocker
def roll_clear(a,signal):
    hz=a.p.hz;w=a.window;n=len(a.t)
    Q=ry(a.h)
    for f in a.feet:
        h,z=rocker(f['p'],f['toe'])
        floor=f['ank'][:,1]-h
        free=1.-smoother(f['lock'],.64,.989)
        tangent=f['ank']-mv(ry(f['yaw']),V(0.,h,z))
        drift=length(np.gradient(smooth(tangent,.018*hz),a.t,axis=0))
        turning=ease(abs(np.gradient(a.h,a.t)),.446,1.427)
        low=.046-.01*smoother(a.v,2.692,3.88)
        risk=.006*np.logaddexp(.0,(low-floor)/.006)
        activity=ease(drift,.53,1.862)*free*turning
        transit=smoother(f['phase'],.172,.384)*(1.-smoother(f['phase'],.498,.726))
        near=activity*risk*transit
        amount=smooth(near,.041*hz)*free
        adjust=np.minimum(amount*(.327+.764*a.runs),.030)
        f['ank'][:,1]+=adjust
        f['release_fix13']=adjust
    solve_legs(a,a.feet,a.world)
def elbow_release(a,signal):
    if signal['arc']:return
    n=a.p.hz
    u=signal['u'];w=signal['press'];r=a.world;s=signal['side']
    force=w*ease(abs(a.request.degrees),67.,151.)
    # Let the outward arm finish braking before the inside arm opens.
    # Preserve each hand's local thumb, palm and finger poses exactly.
    for j,k in [(7,-1.),(33,1.)]:
        delay=.063*k*s
        rise=smoother(u,-.354+delay,-.109+delay)*(1.-smoother(u,.045+delay,.252+delay))
        out=-s*k
        theta=rise*force
        Q=ry(a.h)
        upper=Q@xyz(-theta*(.069+.047*out),0.,theta*.037*k*out)@tr(Q)
        late=np.interp(u-.054,u,theta)
        motion=Q@xyz(late*(.074+.148*out),-.074*k*theta,late*.063*k*out)@tr(Q)
        r[j]=upper@r[j]
        for k0 in range(j+1,j+18):r[k0]=motion@r[k0]
def final_motion(mode,params,debug,models):
    raw,a=run_loaded(mode,params,True,models)
    if np.max(a.braking['power'])<.007:return (raw,a)if debug else raw
    roll_clear(a,a.braking)
    elbow_release(a,a.braking)
    x=fixq(from_world(a.root,a.world)[a.window].copy())
    if mode=='Redirect'and a.request.alignment:x=orient_world(x,a.request.alignment)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid exit')
    return (x,a)if debug else x
def round_exit(params=None,debug=False,*,models=None):
    return final_motion('Sweep',params,debug,models)
def turn_exit(params=None,debug=False,*,model=None):
    return final_motion('Redirect',params,debug,model)
