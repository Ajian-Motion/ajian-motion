"""Condition learned knee flexion before fitting upper limb contacts."""
import numpy as np
from am import L,LEG,HZ,RAD,length,mv,flat,smooth
from pressure_field import infer,mirror
def predict(u):
    return {s:infer(x,'tension')for s,x in ((1,u.X),(-1,mirror(u.X)))}
def guard(y):
    # Limit the influence of small, unevenly represented pose families.
    z=.84*y[:,1]+.16*y[:,0]
    return smooth(np.clip(.83*z,11.8*RAD,56.*RAD),HZ*.178)
def height(a,u,pred,feet):
    offsets=[];weights=[]
    for j,f in zip([69,83],feet):
        goal=pred[f['s']][:,0]
        d=mv(a.r[1],L[j])+a.root-f['ank']
        distance=length(d)
        expected=np.sqrt(length(L[j+1])**2+length(L[j+2])**2+2*length(L[j+1])*length(L[j+2])*np.cos(goal))
        step=2.*np.clip(distance-expected,-.1,.1)
        vertical=step*.5*d[:,1]/np.maximum(distance,.1)
        offsets.append(vertical)
        weights.append(np.exp(-np.minimum(f['lift']/.028,4.)**2))
    z=sum(o*w for o,w in zip(offsets,weights))/(sum(weights)+.22)
    return .031*np.tanh(smooth(z,.059*HZ)/.054)
