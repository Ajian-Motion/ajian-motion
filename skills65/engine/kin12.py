"""AC02 motion math. Arrays are Y up, Z forward, +X actor right. Local XYZW."""
from pathlib import Path
import numpy as np, json
from scipy.spatial.transform import Rotation
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.ndimage import gaussian_filter1d
ROOT=Path(__file__).resolve().parent
# Portable skeleton shared with the public viewer. No character binding required.
rig=json.loads((ROOT.parents[1]/"rig.json").read_text(encoding="utf8"))
ids=rig["ids"]
par=np.asarray(rig["parent"],int)
T=np.asarray(rig["rest"],float)
B=Rotation.from_quat(rig["bind"]).as_matrix()
J=[1,2,3,4,5,6,7,8,9,32,33,34,35,69,70,71,72,83,84,85,86]
bi=np.array([ids.index(i) for i in J])
index={i:k for k,i in enumerate(ids)}
parent=[J.index(par[i]) if par[i]>0 else -1 for i in J]
ID=np.eye(3);EX,EY,EZ=ID
L=T-T[par]
PI=np.pi;RAD=PI/180
LEG=float(np.linalg.norm(L[70])+np.linalg.norm(L[71]))
def tr(a): return np.swapaxes(a,-2,-1)
def mv(r,x):return np.einsum('...ij,...j->...i',r,x)
def dot(a,b):return np.sum(a*b,axis=-1)
def length(a):return np.sqrt(np.maximum(0,dot(a,a)))
def unit(a):return a/np.maximum(length(a)[...,None],1e-9)
def V(x,y,z): return np.stack(np.broadcast_arrays(x,y,z),axis=-1)
def flat(a):return a[...,[0,2]]
def cross(x,y):return np.cross(x,y)
def mix(a,b,u): return a+(b-a)*u
def smooth(v,s,axis=0):return gaussian_filter1d(v,s,axis=axis,mode='nearest') if s>.01 else v
def lin(x,a,b):return np.clip((x-a)/(b-a),0.,1.)
def ease(x,a,b):
    t=lin(x,a,b)
    return t*t*(3-2*t)
def smoother(x,a=0,b=1):
    t=lin(x,a,b)
    return t*t*t*(10-15*t+6*t*t)
def wrap(x): return (x+PI)%(2*PI)-PI
def pitch(v):return np.arctan2(v[...,2],-v[...,1])
def yaw(v):return np.arctan2(v[...,0],v[...,2])
def atan_h(v):return np.arctan2(-v[...,2],v[...,0])
def rotvec(r):return Rotation.from_matrix(r.reshape(-1,3,3)).as_rotvec().reshape(*r.shape[:-2],3)
def expv(v):return Rotation.from_rotvec(v.reshape(-1,3)).as_matrix().reshape(*v.shape[:-1],3,3)
def xyz(x=0,y=0,z=0):
    v=V(x,y,z)
    return Rotation.from_euler('xyz',v.reshape(-1,3)).as_matrix().reshape(*v.shape[:-1],3,3)
def degrees(x=0,y=0,z=0):return xyz(np.asarray(x)*RAD,np.asarray(y)*RAD,np.asarray(z)*RAD)
def ry(y):
    c,s=np.cos(y),np.sin(y);z=0*c
    return np.stack((V(c,z,s),V(z,z+1,z),V(-s,z,c)),axis=-2)
def mat(q):
    q=np.asarray(q)
    return Rotation.from_quat(q.reshape(-1,4)).as_matrix().reshape(*q.shape[:-1],3,3)
def quat(r):return Rotation.from_matrix(r.reshape(-1,3,3)).as_quat().reshape(*r.shape[:-2],4)
def qtime(q):
    q=unit(q)
    q[1:]*=np.cumprod(np.where(dot(q[1:],q[:-1])<0,-1.,1.),0)[...,None]
    return q
def blend(r,s,a):
    return r@expv(rotvec(tr(r)@s)*np.asarray(a)[...,None])
def angle(u,v):return np.arccos(np.clip(dot(unit(u),unit(v)),-1.,1.))
def align(a,b):
    a,b=np.broadcast_arrays(unit(a),unit(b)); v=cross(a,b);c=dot(a,b)
    q=np.concatenate([v,(1.+c)[...,None]],-1)
    if np.any(c<-.99999999):
        h=unit(cross(a,ID[np.argmin(np.abs(a),axis=-1)]))
        q=np.where((c<-.99999999)[...,None],np.concatenate([h,np.zeros_like(c)[...,None]],-1),q)
    return mat(q)
def frame(z,hint):
    z=unit(z)
    x=unit(cross(hint,z))
    return np.stack([x,cross(z,x),z],axis=-1)
def basis(u,v,x,y):return frame(x,y)@tr(frame(u,v))
def decode_local(q,keys=J):
    return B[par[keys]]@mat(q)@tr(B[keys])
def bodyfk(root,q):
    """Fast path when we do not need detailed fingers."""
    rr=decode_local(q)
    p=np.empty(rr.shape[:-1]);p[...,0,:]=root
    for k in range(1,len(J)):
        m=parent[k]
        p[...,k,:]=p[...,m,:]+mv(rr[...,m,:,:],L[J[k]])
        rr[...,k,:,:]=rr[...,m,:,:]@rr[...,k,:,:]
    return p,rr
def fk(a,full=True,neutral=False):
    rr=mat(a[:,3:207].reshape(-1,51,4))
    if not neutral:rr=B[par[ids]]@rr@tr(B[ids])
    p={0:np.zeros_like(a[:,:3]),1:a[:,:3].copy()};r={0:np.broadcast_to(ID,(len(a),3,3))}
    for k in (ids if full else J):
        h=par[k]
        if k!=1:p[k]=p[h]+mv(r[h],L[k])
        r[k]=r[h]@rr[:,index[k]]
    return p,r
def from_world(root,r,neutral=False):
    q=tr(np.stack([r[par[k]] for k in ids],axis=1))@np.stack([r[k] for k in ids],axis=1)
    if not neutral:q=tr(B[par[ids]])@q@B[ids]
    return np.column_stack((root,qtime(quat(q)).reshape(len(q),-1)))
def convert(a,to_neutral):
    q=mat(a[:,3:207].reshape(-1,51,4))
    r=B[par[ids]]@q@tr(B[ids])if to_neutral else tr(B[par[ids]])@q@B[ids]
    return np.column_stack((a[:,:3],qtime(quat(r)).reshape(len(q),-1),a[:,207:]))
def asbody(a):
    return bodyfk(a[:,:3],a[:,3:207].reshape(len(a),51,4)[:,bi,:])
def local(a):
    return decode_local(a[:,3:207].reshape(len(a),51,4),ids)
def fixq(a):
    a[:,3:207]=qtime(a[:,3:207].reshape(-1,51,4)).reshape(-1,204)
    return a
def sample(a,t,grid=None):
    src=fixq(np.array(a,dtype='f8',copy=True));n=len(a)
    if grid is None:grid=np.linspace(0,1,n)
    y=CubicSpline(grid,src,axis=0)(np.clip(t,grid[0],grid[-1]))
    return fixq(y)
def set_world_parent(r,j,new):
    diff=new@tr(r[j])
    todo={j}
    for k in ids:
        if k==j or par[k] in todo:
            todo.add(k);r[k]=diff@r[k]
def ground(p,r,w):
    return np.stack([p[w]+mv(r[w],a) for a in [[0,-T[w,1]+.001,-.025],[0,-T[w,1]+.001,.041]]] +
                    [p[w+1]+mv(r[w+1],x) for x in [[0,-T[w+1,1]+.002,.001],[0,-T[w+1,1]+.005,.055]]],axis=1)
def sole_area(p,r,w):
    g=ground(p,r,w)
    # On banked support a foot may be in contact on the outer or inner edge.
    # Match lateral ball/heel samples to the same longitudinal markers.
    q=np.stack([mv(r[w],EX),mv(r[w],EX),mv(r[w],EX),mv(r[w+1],EX)],1)
    edge=q*np.array([.022,.028,.030,.022])[None,:,None]
    return np.concatenate([g,g+edge,g-edge],axis=1)
def flatten_heading(a,angle,centre=(0,0,0),offset=(0,0,0)):
    q=mat(a[:,3:7])
    r=ry(angle)
    a=a.copy();a[:,:3]=mv(r,a[:,:3]-centre)+offset
    a[:,3:7]=qtime(quat(B[0].T@r@B[0]@q))
    return a
def orient(p):
    return np.unwrap(atan_h(.57*unit(p[:,17]-p[:,13])+.43*unit(p[:,10]-p[:,6])))
def canon(a,h=None):
    if h is None:
        p,r=asbody(a)
        h=np.median(orient(p))
    return flatten_heading(a,-h,a[0,:3]*[1,0,1])
def tail(a,t):
    # Uniform local playback defaults. Identical overlay for every research arm.
    x=np.zeros((len(t),221))
    x[:,:207]=a[:,:207]
    x[:,207]=x[:,208]=np.maximum(0,np.exp(-(((t-.96)%3.54-1.77)/.054)**2))
    x[:,209]=.08;x[:,210]=0;x[:,211]=.115;x[:,212]=.034;x[:,213]=.258
    x[:,214:216]=-1;x[:,220]=1
    return x
