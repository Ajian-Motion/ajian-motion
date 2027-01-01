"""Portable conditional estimates for the passing phase. SI positions, degrees."""
import numpy as np
def cross_features(v,ank,lift,hip,face,yaw,delta):
    a=(np.array(v)-3.55)/1.43
    b=(np.array(ank)-.14)/.071
    c=(np.array(lift)-.134)/.067
    y=(np.array(hip)-.714)/.084
    g=(np.array(face)+15.)/18.
    r=(np.array(yaw)+22.)/21.
    d=(np.array(delta)+.37)/.7
    return np.clip(np.stack(np.broadcast_arrays(a,b,c,y,g,r,d,b*g,g*r,g*g,b*c),axis=-1),-3.,3.)
def estimate(net,*args):
    x=cross_features(*args)
    return np.clip(((x-net['mu'])/net['sd'])@net['w']+net['y0'],net['low'],net['high'])
