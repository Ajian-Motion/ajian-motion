"""I9 | Predict when hips, shoulders and head turn across the first
two support changes. No lookup, alignment, or stored joint poses.
"""
import os
from kin12 import *
from pathlib import Path
from functools import lru_cache
from scipy.interpolate import PchipInterpolator
def clock_input(degrees,speed,beat,support,flavor):
    angle=(abs(degrees)-102.)/60.
    v=np.clip((speed-1.47)/1.45,-1.,1.51)
    rate=np.clip((beat-.535)/.145,-2.4,1.8)
    values=[v*0.+1.]
    if flavor>=1:values+=[angle]
    if flavor>=2:values.extend((v,rate))
    if flavor>=3:values.extend((angle*rate,angle*v,angle**2))
    if flavor>=4:values.extend((v*rate,v*v,rate*rate))
    if flavor>=5:values.extend((support,support*angle,support*rate))
    return np.stack(np.broadcast_arrays(*values),axis=-1)

@lru_cache(2)
def depart_field(path=None):
    p=Path(path)if path else Path(os.environ['AM12_MODELS'])/'I9/depart.npz'
    with np.load(p,allow_pickle=False)as z:return {k:z[k]for k in z}

def raw_times(data,deg,speed,beat,support):
    x=clock_input(deg,speed,beat,support,int(data['flavor']))
    prop=x@data['matrix']
    lo=data['lo'];hi=data['hi']
    return np.maximum(lo,np.minimum(hi,prop))
def turn_knots(field,deg,speed,interval,effort):
    # Phase zero is the first swing and phase one the other swing.
    # Preserve head anticipation without allowing a full head turn while
    # the lifter is still watching the parcel leave its support.
    duration=np.clip(interval,.32,.719)
    y=raw_times(field,deg,speed,duration,effort).reshape(3,3).copy()
    mid=y[:,1]
    mid[0]=np.clip(mid[0],.132,.783)
    mid[1]=np.clip(mid[1],mid[0]-.244,mid[0]+.154)
    mid[2]=np.clip(mid[2],mid[1]-.456,mid[1]-.078)
    for j in range(3):
        y[j,0]=np.clip(y[j,0],mid[j]-1.163,mid[j]-.441)
        y[j,2]=np.clip(y[j,2],mid[j]+.417,mid[j]+1.193)
    return y

def drive(t,knots,first,second,amount):
    beat=max(.295,second-first)
    x=(t-first)/beat
    base=np.array([.0,.0,.12,.5,.88,1.,1.])
    curves=[]
    for k in knots:
        low=k[0]-.685;hi=k[2]+.687
        nodes=np.r_[low-.5,low,k,hi,hi+.5]
        values=PchipInterpolator(nodes,base)(np.clip(x,nodes[0],nodes[-1]))
        curves.append(values*amount)
    return curves
