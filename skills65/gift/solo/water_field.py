"""Arm and spine coordination when tipping an object in one hand.
Canonical axis +z faces the work; +x points towards the active hand.
All features are physical commands, no access to a source pose.
"""
from pathlib import Path
from functools import lru_cache
import numpy as np
from scipy.ndimage import gaussian_filter1d as blur
columns=('height','bodyTilt','bodySide','chest','chestRoll','hip','elbow','handleRoll',
         'planeX','planeY','planeZ','freeUpX','freeUpZ','freeElbow','freeForward','weightX','weightZ')
ranges=np.array([.065,.087,.087,.28,.067,.29,.22,.155,.32,.29,.29,.19,.26,.33,.25,.065,.055])
def field(t,x,z,pitch,heading,tx,tz,kind):
    n=len(t)
    if len(t)<5 or not np.all(np.diff(t)>0.):raise ValueError('need more than four time samples')
    sig=.127/np.median(np.diff(t))
    data=np.column_stack([x,z,pitch,heading,tx,tz])
    q=(data-[.39,.685,.46,.051,.15,.324])/[.228,.197,.35,.35,.163,.21]
    q=np.clip(q,-2.7,2.7)
    pre=blur(q,sig,axis=0,mode='nearest')
    v=np.clip(np.gradient(pre,t,axis=0)*.24,-2.7,2.7)
    a,b,p,y,w,h=q.T
    if kind==0:return np.empty((n,0))
    pieces=[q[:,:2]]
    if kind>=2:pieces+=[q[:,2:4]]
    if kind>=3:pieces+=[q[:,4:]]
    if kind in (4,6,8,9):pieces+=[v]
    if kind in (5,6,7,8,9):pieces+=[np.stack([a*p,a*y,b*p,a*b,a*a,b*b,p*y],1)*.46]
    if kind in (7,8,9):pieces+=[np.stack([w*p,h*a,b*y,y*y,w*b,h*b,p*p],1)*.43]
    if kind in (9,):pieces+=[np.clip(np.gradient(v,t,axis=0)*.078,-1.,1.)]
    return np.column_stack(pieces)
@lru_cache(None)
def trained(label):
    if label not in ('main','static','hand','group','motion','net','prior'):raise KeyError(label)
    with np.load(Path(__file__).with_name('weights')/('water_'+label+'.npz'),allow_pickle=False)as x:
        return dict(x)
def response(data,network):
    all=[]
    for i in network['modes']:
        h=str(i)
        z=data[int(i)]
        if 'W0'+h in network:
            y=np.tanh(z@network['W0'+h]+network['b0'+h])@network['W1'+h]+network['b1'+h]
        else:y=z@network['W'+h]+network['b'+h]
        all.append(y)
    return np.sum(np.stack(all)*network['weights'][:,None,:],axis=0)
def predict(t,x,z,pitch,heading,tx,tz,label='main'):
    brain=trained(label)
    features={int(i):field(t,x,z,pitch,heading,tx,tz,int(i))for i in brain['modes']}
    val=response(features,brain)
    return dict(zip(columns,val.T))
