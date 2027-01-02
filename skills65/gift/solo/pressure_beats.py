"""Correlated stride-level variations for sustained effort. Covariance is measured
between the same leg one cycle apart, never a per-frame random distribution.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from am import smooth,HZ
from pressure_field import load
def deviations(u):
    p=u.cmd;phase=u.phase
    k=np.arange(np.floor(phase.min()*2.)-2.,np.ceil(phase.max()*2.)+3.)*.5+.148
    factor=load('beats')['coeff']
    rng=np.random.default_rng(int(p.seed))
    z=rng.standard_normal((len(k),factor.shape[1]))
    z=1.59*np.tanh(z/1.59)
    raw=z@factor.T
    # Smooth time, shoulder, pelvis and arm differences as one vector.
    pulse=CubicSpline(k,raw,axis=0)(phase)
    v=smooth(pulse,.083*HZ)
    weight=np.full(u.n,p.variation)
    if p.window:weight*=u.pause.clock
    # A narrow upper bound prevents a single seed from changing the nature of the task.
    bounds=np.array([.118,.072,.068,.081,.094,.024,.067,.067,.063,.043,.043,.054])
    return bounds*np.tanh(v/bounds)*weight[:,None]
def schedule_beats(u):
    from pressure_drive import integrate
    wave=deviations(u)
    rate=u.hz*np.exp(-wave[:,0])
    phase=integrate(rate)
    clip=u.use
    factor=np.ptp(u.phase[clip])/np.maximum(np.ptp(phase[clip]),1.e-5)
    if u.cmd.window:
        factor=np.ptp(u.phase)/np.maximum(np.ptp(phase),1.e-5)
    u.hz=rate*factor
    u.phase=u.X[:,0]=u.phase[clip.start]+factor*(phase-phase[clip.start])
    u.variations=wave
def apply_beats(u):
    b=u.body;dev=u.variations
    b.pitch+=dev[:,1];b.side+=dev[:,2];b.twist+=dev[:,3]
    b.hips+=dev[:,4];b.hipY+=dev[:,5];b.offset+=dev[:,8];b.hipX+=dev[:,11]
    u.part[1].reach+=dev[:,6];u.part[-1].reach+=dev[:,7]
    u.part[1].elbowHigh+=dev[:,9];u.part[-1].elbowHigh+=dev[:,10]
