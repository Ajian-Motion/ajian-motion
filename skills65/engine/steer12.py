"""Learned direction lead and swing clearance for the move family.
The path is geometry. Foot rotations are chosen per stance, not mirrored clip rotations."""
from phase12 import *
@lru_cache(1)
def steering():
    with np.load(model_folder()/'M3/anticipation.npz') as s:return dict(s)
def learned_turn(a):
    h=a.h;v=a.v;r=a.runs
    g=steering()
    tx=np.stack([a.shift(h,k)-h for k in g['delays']],1)
    acc=np.gradient(h,a.t)*v
    result=np.column_stack([tx,tx*np.clip((v[:,None]-1.43)/1.95,-.5,1.6),acc])@g['coeff']
    def soft(x,cap):return np.tanh(x/cap)*cap
    hip,chest,eye,lean=smooth(result,.061*a.p.hz).T
    # Reduce extrapolation on sharp bends and during the two planted phases.
    load=ease(v,.10,.72)
    a.extra_yaw=load*soft(.58*hip,.128)
    a.pose_lead=load*soft((.83-.26*r)*chest+(.17+.26*r)*(a.shift(h,.083)-h),.249)
    a.gaze_lead=soft(.81*eye+.19*(a.shift(h,.237)-h),.627)
    bank=load*soft(.79*lean+.21*acc*.062,.258)
    a.extra_side=bank
    a.extra_roll=-.52*bank
    a.tilt_corr=-.85*bank
    a.arms_turn=a.pose_lead*.67+a.extra_yaw*.13
    a.extra_lean=np.tanh(a.propel*.43)*.023
    if getattr(a,'running_mode','raw')=='kinetic' and np.max(r)>.001 and np.ptp(h)>.001:
        from corner12 import response
        response(a)
    a.steer_angles=np.stack([a.extra_yaw,a.pose_lead,a.gaze_lead,bank],axis=1)
def separate(a,feet):
    # When two curved swing paths share the same space only lift/redirect
    # the foot that is already moving. The active support never gets pushed aside.
    axis=a.R[:,:,0];forward=a.R[:,:,2]
    for _ in range(2):
        delta=feet[1]['ank']-feet[0]['ank']
        z=dot(delta,forward);x=dot(delta,axis)
        target=(.104+.007*a.runs)*np.exp(-(z/.262)**4)
        need=.005*np.logaddexp(0,(target-x)/.005)*np.exp(-(z/.378)**4)
        if need[a.window].max()<.004:break
        for s,f in zip((-1,1),feet):
            prog=f['rom']
            prop=np.sin(PI*prog)**2
            correction=need*0
            for i in np.unique(f['k']):
                ids=(f['k']==i)
                if not (prop[ids]>.18).any():continue
                relevant=ids&(np.abs(z)<.215)&(prop>.17)
                if not relevant.any():continue
                mag=np.max(need[relevant]/np.maximum(.5,prop[relevant]))
                correction[ids]=min(mag,.148)*prop[ids]
            correction=smooth(correction,.032*a.p.hz)
            f['ank']+=axis*(s*correction[:,None])
            f['arc_delta']=f.get('arc_delta',0)+correction
