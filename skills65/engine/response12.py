"""Coordinated low-frequency motion around a change in support.
Only reads aggregate model parameters. The same latent is shared by both
arms, chest, waist and clavicles for the entire manoeuvre.
"""
from phase12 import *
from kin12 import smoother
@lru_cache(None)
def load_group(family):
    with np.load(model_folder()/'M3'/(family+'-upper.npz')) as g:return dict(g)
def wave(family,x,q,lead=0,seed=371,life=.83):
    data=load_group(family);g=data['grid'];knots=data['knots']
    val=np.clip(x,*knots[[0,-1]])
    read=lambda key:PchipInterpolator(knots,data[key][int(lead)],axis=0)(val)
    base=read('base');target=read('amplitude')
    mean=read('template')
    rng=np.random.default_rng(seed+23711)
    z=rng.normal(0.,1.,len(data['modes']))
    z=.844*np.tanh(z/1.087)*read('scales')*life
    w=mean+np.einsum('r,rtk->tk',z,data['modes'])
    # Correct shrinkage of a population curve without replacing its phase.
    selected=w[abs(g)<1.34]
    span=np.ptp(np.quantile(selected,[.06,.94],axis=0),axis=0)
    gain=np.exp(.76*np.log((.021+target)/(.021+span)))
    gain=limit(gain,.74,2.19,.093)
    # Preserve role-dependent asymmetric biases in the average arm posture.
    y=base+(w-selected.mean(0))*gain
    r=CubicSpline(g,y,axis=0)(np.clip(q,*g[[0,-1]]))
    return dict(zip(data['fields'].tolist(),r.T))
def combine_steps(t,episodes,hz):
    acc=None;weight=t*0.
    for sample,k in episodes:
        if acc is None:acc={f:np.zeros_like(t)for f in sample}
        for f in acc:acc[f]+=k*sample[f]
        weight+=k
    return {f:smooth(v/np.maximum(weight,.03),.032*hz)for f,v in acc.items()}
def apply_signal(a,y,s,body,arm,amount):
    f=a.y
    # Decompose rotation about the common yaw. The target does not turn twice.
    rel=(f['chest_yaw']+a.pose_lead)-(f['hip_yaw']+a.extra_yaw)
    gap=limit(y['yawgap']*s,-.28,.28,.025)
    delta=(gap-rel)*amount*body
    a.pose_lead=a.pose_lead+delta*.69
    a.extra_yaw=a.extra_yaw-delta*.31
    scale=amount*body
    f['chest_roll']=mix(f['chest_roll'],limit(1.09*y['shoulder']*s,-.225,.225),scale)
    f['hip_roll']=mix(f['hip_roll'],limit(y['hiproll']*s,-.158,.158),scale*.92)
    f['side_bend']=mix(f['side_bend'],limit(y['lean']*s,-.16,.16),scale)
    f['pitch']=mix(f['pitch'],limit(y['pitch']-.017,-.138,.268),scale*.9)
    # The opening side and the following side share the same sample.
    for sign in (-1,1):
        src='r' if sign==s else 'l'
        tag='r_' if sign==1 else 'l_'
        upper=limit(y[src+'arm'],-.54,.385,.018)
        elbow=limit(y[src+'elbow'],.142,.922,.032)
        low=upper+elbow
        w=amount*arm
        f[tag+'up_arm']=mix(f[tag+'up_arm'],upper,w)
        f[tag+'fore']=mix(f[tag+'fore'],low-.022,w)
        f[tag+'out_arm']=mix(f[tag+'out_arm'],limit(y[src+'out']+.037,.148,.392),w*.72)
        f[tag+'out_fore']=mix(f[tag+'out_fore'],limit(y[src+'w']+.061,-.117,.26),w*.69)
