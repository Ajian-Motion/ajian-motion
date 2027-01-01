"""Slow correlated changes in the upper body during a low hold."""
from lower_field12 import *
@lru_cache(1)
def low_rest():
    with np.load(model_folder()/'S6/hold.npz',allow_pickle=False)as z:return dict(z)
def sway_low(t,seed,life):
    m=low_rest();rng=np.random.default_rng(seed+3349)
    n=len(m['modes'])
    phase=rng.uniform(-PI,PI,(3,n))
    freq=rng.uniform(-.074,.112,(3,n))+m['band'][:,None]*np.array([[.517],[.961],[1.516]])
    wt=np.array([.721,.583,.318])
    basis=np.cos(2.*PI*t[:,None,None]*freq[None]+phase[None])
    q=np.einsum('ijk,j->ik',basis,wt)*1.401
    change=q@m['modes']
    scale=1.89*np.maximum(.0001,m['amplitude'])
    return np.tanh(change/scale)*scale*life

