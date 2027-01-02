"""Small slow changes in bearing and reach for an extended pour."""
from pathlib import Path
from functools import lru_cache
import numpy as np
@lru_cache(1)
def distribution():
    with np.load(Path(__file__).with_name('weights')/'water_motion_extra.npz')as x:return dict(x)
def rhythm(t,seed,data=None):
    d=distribution()if data is None else data
    terms=d['cos']+1.j*d['sin']
    n,r,k=terms.shape
    rng=np.random.default_rng(int(seed)+1291)
    phase=rng.uniform(-np.pi,np.pi,(n,r))
    freq=d['freq'][:,None]*rng.uniform(.884,1.125,(n,r))
    mag=rng.uniform(.88,1.095,(n,r))
    uniform=np.exp(1.j*(phase+2.*np.pi*freq*t[:,None,None]))*mag
    return np.einsum('tab,abc->tc',uniform,terms).real
def soft(x,limits):
    return limits*np.tanh(x/limits)
def state(u):
    f=rhythm(u.t,u.c.seed)
    return f*u.c.life
def apply(learned,columns,rows,gain):
    scales=np.array([.077,.115,.072,.157,.092,.17,.16,.14,.132,.149,.129,.139,.13,.178,.211,.048,.059])
    for key,d in zip(columns,soft(rows[:,4:],scales).T):learned[key]+=gain*d
