"""Run-to-run and adjacent-step coordination. One latent drives all limbs."""
from phase12 import *
@lru_cache(1)
def params():
    with np.load(model_folder()/'M4/variation.npz')as f:return dict(f)
def sample(a):
    data=params()
    act=getattr(a,'power',np.zeros_like(a.t))
    if a.p.variation is None:gain=act*.68
    else:gain=float(a.p.variation)
    if np.max(gain)<1.e-5 or a.p.life<=.0001 or not np.any(a.runs):return
    w=a.p.life*gain*a.runs
    rng=np.random.default_rng(a.p.seed+18443)
    z=rng.normal(size=len(data['charge']))
    f=harmonics(a.phi,(data['charge'].shape[1]-1)//2)
    def synth(y,d):
        series=np.stack([time_noise(a.t,rng,1.064+.109*(i%5),.94) for i in range(len(y))],1)
        cond=.49*z[None,:]+.68*series
        mixed=1.68*np.tanh(cond/1.68)
        return np.einsum('ij,ih,jhk->ik',mixed,f,y)
    value=synth(data['relaxed'],0)*(1-act[:,None])+synth(data['charge'],1)*act[:,None]
    for i,k in enumerate(data['fields'].tolist()):
        sub=k[2:] if k[:2]in ('l_','r_') else k
        lift=dict(knee=.38,hip_knee=.41,pole=.28,out_arm=.54,out_fore=.64,fore=.91,up_arm=.96,
                  hip_yaw=.65,chest_yaw=.77,hip_roll=.59,chest_roll=.72,side_bend=.54,pitch=.83,neckx=.47).get(sub,.8)
        change=lift*w*value[:,i]
        a.y[k]=a.y[k]+change
        if k=='pitch' and hasattr(a,'power'):a.sprint[k]=a.sprint[k]+change
    for side in 'lr':
        b=side+'_up_arm';f=side+'_fore'
        limit0=a.y[b]+.34
        a.y[f]=mix(a.y[f],limit(a.y[f],limit0,2.593,.06),a.runs)
    a.model_variation=value*w[:,None]
