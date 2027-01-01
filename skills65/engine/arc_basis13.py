"""Body coordinates at the outward support, used for training and inference.
Canonical X points to the outside of a turn. Ground and speed use metres.
"""
import os
from kin12 import *
from scipy.interpolate import BSpline
from functools import lru_cache
from pathlib import Path

def during(u,knots):
    return BSpline(knots,np.eye(len(knots)-4),3,extrapolate=False)(np.clip(u,knots[3],knots[-4]))
def conditions(v,w,turn,depth,swing,duration):
    drive=np.clip((v-2.65)/.87,-1.44,1.56)
    leave=np.clip((w-2.58)/.864,-1.33,1.51)
    ang=np.clip((abs(turn)-83.)/42.,-1.28,1.35)
    press=np.clip((.96-depth)/.287,-.35,1.74)
    air=np.clip((swing-.476)/.136,-1.29,1.22)
    land=np.clip((duration-.217)/.11,-1.31,1.32)
    return np.array([1.,drive,leave,ang,press,air,land,press*air,press*ang,(leave-drive)*.38*land])
def landmarks(z,s):
    # Root-relative dictionary of points, indexed like the rig. No dependence on asset files.
    face=atan_h(z[33]-z[7])
    hip=atan_h(z[83]-z[69])
    chest=mv(ry(-face),(z[33]+z[7])*.5-z[1])
    body=np.stack([np.arctan2(chest[:,2],chest[:,1]),s*np.arctan2(chest[:,0],chest[:,1]),s*wrap(face-hip)],1)
    scale=np.array([s,1.,1.])
    def limb(j,theta):
        return [mv(ry(-theta),z[k]-z[j])*scale for k in (j+1,j+2)]
    lo=69 if s<0 else 83
    h0=7 if s<0 else 33
    knee,foot=limb(lo,hip)
    tip=mv(ry(-hip),z[lo+3]-z[lo+2])*scale
    inner=152-lo
    kneeB,footB=limb(inner,hip)
    # Absolute elbow and wrist relative to their shoulder; preserve shoulder width.
    outer=limb(h0,face)
    other=limb(40-h0,face)
    return np.column_stack([body,knee,foot,tip,kneeB,footB,*outer,*other])
def format_motion(x,s):
    return landmarks(fk(x,False)[0],s)
def predict_curve(a,t,terms):
    return during(t,a['u'])@np.tensordot(terms,a['theta'],axes=1)
@lru_cache(1)
def bend_model():
    with np.load(Path(os.environ['AM12_MODELS'])/'M9B/phase.npz',allow_pickle=False)as net:return dict(net)
