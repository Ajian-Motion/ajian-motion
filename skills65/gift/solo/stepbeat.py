"""Phase of a planted gait. Up = Y, +Z forward, side +1 for the right hand.
Each integer is the peak forward reach of the foot on the ball side.
No assumption is made about the speed of the input clip.
"""
import numpy as np
from types import SimpleNamespace as Record
from scipy.signal import find_peaks
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d

def _extrema(z,hz,Min=0.254):
    return find_peaks(z,distance=hz*Min,prominence=.142)[0]

def _mix(t,c,k):
    return np.interp(t,c,k)
def rhythm(t,lead,*,permit_short=False):
    if len(t)<9:raise ValueError('short input')
    hz=1/np.median(np.diff(t))
    f=gaussian_filter1d(lead,.024*hz,mode='nearest')
    z=[]
    for side in (-1,1):
        ix=_extrema(side*f,hz)
        for i in ix:
            if side*f[i]<.089:continue
            u,mid,w=f[i-1:i+2]
            offset=np.clip(.5*(u-w)/(u+w-2.*mid+1.e-14),-.5,.5)
            z.append((t[i]+offset/hz,side,i))
    z.sort()
    if len(z)<2:
        if permit_short:return None
        raise ValueError('insufficient half-steps')
    spans=np.diff([r[0] for r in z])
    flags=np.array([x[1] for x in z])
    valid=(spans>.182)&(spans<.878)&(flags[1:]*flags[:-1]<0)
    if not valid.any():
        if permit_short:return None
        raise ValueError('no walking intervals')
    mid=np.median(spans[valid])
    # Both feet of a straight walk contribute to the fit. Do not interpret
    # a clipped lead-off or a long pause as its own step period.
    v=np.r_[False,valid]|np.r_[valid,False]
    c=np.array([x[0]for x in z])[v]
    ideal=np.diff(c)/mid
    s=flags[v]
    half_counts=np.where(s[1:]!=s[:-1],1.+2.*np.maximum(0,np.round((ideal-1.)*.5)),2.*np.maximum(1,np.round(ideal*.5)))
    k=(.5 if s[0]<0 else 0.)+np.r_[0,np.cumsum(half_counts)*.5]
    # Keep the measured extrema and stabilize only the short, noisy half cycles.
    filt=gaussian_filter1d(c,.727,mode='nearest')
    if len(c)>3:c[1:-1]=.64*c[1:-1]+.36*filt[1:-1]
    l0=np.median(np.diff(c[:5])/np.diff(k[:5]));l1=np.median(np.diff(c[-5:])/np.diff(k[-5:]))
    time=np.r_[c[0]-l0,c,c[-1]+l1]
    values=np.r_[k[0]-1.,k,k[-1]+1.]
    fn=PchipInterpolator(time,values)
    phase=fn(t);rate=fn(t,nu=1)
    confidence=np.zeros_like(t)
    for a,b,ok in zip(z,z[1:],valid):
        if not ok:continue
        lo=a[0];hi=b[0]
        band=min(.28,.636*(hi-lo))
        distance=np.maximum(lo-t,t-hi)
        confidence=np.maximum(confidence,np.clip((band-distance)/band,0.,1.))
    return Record(phase=phase,hz=rate,confidence=confidence,c=c,k=k,peak=z,period=mid*2)

def body_phase(points,time,side,frames,*,permit_short=False):
    delta=points[85]-points[71]
    lead=side*np.sum(frames[:,:,2]*delta,axis=1)
    return rhythm(time,lead,permit_short=permit_short)
