"""Relative pelvis and shoulder response. The same movement may be reached
from many stances: use the measured step of the actor, not just the goal."""
import os
from pace_field13 import *
def balance_vars(row,count):
    v=feature_group(*row)
    h,dist,theta,elbow,step,load,place=[v[...,i]for i in (0,2,4,5,7,11,9)]
    z=np.stack([h,place,step,dist,theta,elbow,step*h,step*dist,h*theta,load,place*step,place*h],axis=-1)
    return z[...,:count]
def balance_basis(t,n):
    return pose_basis((t+.64)/1.35,n)
@lru_cache(1)
def body_data():
    with np.load(Path(os.environ['AM12_MODELS'])/'Passing/support.npz',allow_pickle=False)as f:return dict(f)
def balance_plan(args,t,learned=None):
    w=body_data()if learned is None else learned
    z=balance_vars(args,len(w['mean']))
    a=np.clip((z-w['mean'])/w['sd'],-2.1,2.1)
    b=(a@w['weights']+w['base']).reshape(*z.shape[:-1],-1,int(w['channels']))
    return np.einsum('...bk,tb->...tk',b,balance_basis(t,b.shape[-2]))
