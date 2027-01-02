"""Jointly predicted phase response, with an independent variation control.
A positive response redistributes the recurring component of upper-body motion.
The measured head direction is used only as a conditioned suggestion.
"""
import numpy as np
from scipy.ndimage import gaussian_filter1d
import portage_field as pf
def band(values,hz):
    return values-gaussian_filter1d(values,.225*hz,axis=0,mode='nearest')
def basis(x,kind,order):
    vals=pf.terms(x,kind)
    p=pf.basis(x[:,0],order)[:,1:]
    return (p[:,:,None]*vals[:,None,:]).reshape(len(x),-1)
def combined(x,y,hz,m,level):
    n=len(x)
    z0=np.column_stack((y,pf.terms(x,int(m['look']))@m['face']))
    shift=basis(x,int(m['stim']),int(m['order']))@m['rhythm']
    full=band(shift,hz)
    current=band(z0,hz)
    delta=m['gain']*full-current
    scale=m['cap']
    change=level*scale*np.tanh(delta/scale)
    # Keep step and ankle surfaces in the dedicated lower-body predictor.
    change[:,13:37]=.0
    return z0+change
def related(n,hz,seed):
    m=pf.weights('refit')
    times=m['sigma']*hz
    latent=np.random.default_rng(seed).normal(size=(n,len(times)))
    for j,w in enumerate(times):
        t=np.arange(-round(4*w),round(4*w)+1)
        val=np.exp(-.5*t*t/w**2)
        u=np.linalg.norm(val)/val.sum()
        latent[:,j]=gaussian_filter1d(latent[:,j],w,mode='reflect')/u
    return m['limits']*np.tanh((latent@m['response'])/m['limits'])
def apply(u,y):
    m=pf.weights('gates')
    z=combined(u.x,y,60.,m,u.c.response)
    if u.c.variation:
        z+=related(len(y),60.,u.c.seed)*u.c.variation
    u.eyes=gaussian_filter1d(z[:,73:],60.*.062,axis=0,mode='nearest')
    u.eyes[:,[0,2]]*=u.c.high
    return z[:,:73]
