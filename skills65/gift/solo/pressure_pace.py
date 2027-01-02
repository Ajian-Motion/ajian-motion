"""Optional low-frequency shifts. Designed for an offline push task.
An authored clock (player motion or timed cues) is left unchanged by default.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from am import smooth,HZ,LEG,smoother
from pressure_field import load

def prepare(u):
    p=u.cmd
    a,b=p.window if p.window else (0.,p.seconds)
    # One smoothly varying correlated process, without independent joint noise.
    knots=np.arange(min(-2.,u.t[0]-1.),u.t[-1]+1.23,.54)
    c=load('drift')['coeff']
    rng=np.random.default_rng(int(p.seed)+884)
    raw=rng.normal(size=(len(knots),4))
    waves=CubicSpline(knots,raw@c.T)(u.t)
    limits=np.array([.11,.069,.046,.017])
    waves=limits*np.tanh(waves/limits)*p.drift
    move=smoother(u.t,a,a+.627)*smoother(b-u.t,.0,.711)
    waves*=move[:,None]
    u.strain=waves
    # Reparameterise within the existing route. The endpoints and geometry
    # are identical down to the original discretisation. The articulated
    # skeleton remains on its own continuous contact clock.
    if p.turns or p.steering:return
    weight=np.maximum(u.v,.08)*(u.pause.wave if p.window else 1.)
    deviation=weight*waves[:,0]
    avg=np.sum(deviation)/np.maximum(.001,np.sum(weight*move))
    dv=deviation-weight*avg*move
    from pressure_drive import integrate
    delta=integrate(dv[:,None]*u.B[:,:,2])
    u.axis+=delta
    u.grip+=delta

def posture(u):
    w=u.strain
    b=u.body
    b.pitch+=w[:,1]
    b.hipY+=w[:,3]/LEG
    b.offset+=w[:,2]/LEG
    for arm in u.part.values():
        # A portion of the longitudinal change comes from the torso turn.
        arm.reach+=(w[:,2]-.21*w[:,1])/.478
