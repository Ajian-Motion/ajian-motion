"""Stair-specific amplitude, torso/arm co-variation and gaze.
All residuals span a whole pass and depend on the command, never a take.
"""
from step_model12 import *
@lru_cache(1)
def load_life():
    with np.load(model_folder()/'M7/step-life.npz',allow_pickle=False)as z:return dict(z)
def amplify(a):
    info=a.schedule;p=a.p;q=load_life()
    gain=p.emphasis
    if gain<=.0 or not p.response:return
    t=a.t;clock=a.passClock;ids=info['k'];run=info['run']
    phase=(clock+(0. if p.left_lead else 1.))*.5
    hz=p.hz
    speed=info['at_time']
    z=basis(info['ds'],info['rs'],speed,run,0.,p.assertive)
    target=z@q['bands']
    want=sample(ids,target,clock)
    # Preserve correlated variation. Vary both sides of a stride together
    # with a slow component and a smaller change at alternating supports.
    vec=q['modes']
    rng=np.random.default_rng(p.seed+36911)
    b=np.stack([time_noise(phase,rng,.94+(i%3)*.233,.74)+.44*rng.normal() for i in range(len(vec))],1)
    f=harmonics(phase,3)
    delta=np.einsum('nb,nh,bhk->nk',1.67*np.tanh(b/1.67),f,vec)
    limited=q['scale'][None,:]*np.tanh(delta/q['scale'][None,:])
    original=a.stairResponse
    amp=a.stair*gain
    waveLength=float(np.median(speed[info['direction']>.0])*2.)
    # Use local excursion relative to the learned median across the two
    # activities; never remove actual head orientation or intent to turn.
    for j,name in enumerate(q['labels'].tolist()):
        x=original[name]
        length0=waveLength*hz
        motion=x-smooth(x,length0*.39)
        extent=2.756*np.sqrt(smooth(motion*motion,length0*.39)+1.e-9)
        size=limit(want[:,j],.31*q['width'][j],2.766*q['width'][j],q['width'][j]*.09)
        mult=limit(size/np.maximum(extent,.102*q['width'][j]),.812,1.797,.077)
        if name in ['sway','height']:mult=limit(mult,.89,1.36,.044)
        increment=motion*(mult-1.)*q['gain'][j]+limited[:,j]*p.life*.43
        original[name]=x+amp*increment
    a.life_constraints=want

