"""Simultaneous offline correction of contact, rolling ankles and both knees.

Each instant is joined to its two neighbours. A small residual in ankle placement
is preferable to a sudden knee extension. Minimises changes to learned knee motion,
not total human motion. Banded least squares keeps this inexpensive on CPU.
"""
import numpy as np
from scipy.linalg import solveh_banded
from phase12 import *
from feet12 import rocker
from kin12 import EZ, EY
D=10
def normal_matrix(n,hz):
    size=n*D
    bands=np.zeros((2*D+1,size))
    bands[0]=1
    lambdas=np.array([.051,.064,.047,.047,.034,.034,.044,.044,.050,.050])
    curves=np.array([.038,.052,.038,.038,.029,.029,.031,.031,.049,.049])
    for k,w in enumerate([lambdas,curves]):
        vals=[1.,-1.] if not k else [1.,-2.,1.]
        weights=np.tile((w*hz)**(2*(k+1)),n-k-1)
        for i,v in enumerate(vals):
            for j in range(i,len(vals)):
                bands[(j-i)*D,i*D:i*D+len(weights)]+=weights*v*vals[j]
    return bands
def linear_step(bands,A,b):
    n=len(b)
    block=A.swapaxes(1,2)@A
    lhs=bands.copy()
    for offset in range(D):
        lhs[offset].reshape(n,D)[:,:D-offset]+=np.diagonal(block,offset,1,2)
    rhs=np.einsum('nkd,nk->nd',A,b)
    return solveh_banded(lhs,rhs.ravel(),lower=True,overwrite_ab=True,overwrite_b=True,check_finite=False).reshape(n,D)
def prepare(a,f,hip,j):
    v=a.runs
    # The angle-response mask lets a lifted foot roll more easily than one flat on the floor.
    release=ease(f['phase'],.37-.12*v,.535-.205*v)
    locked=1.-f['lock']
    contact_angle=f.get('relative_pitch',f['p'])
    flex=ease(contact_angle,.007,.205)*release
    footADJ=(.26*locked+.97*flex)*(.126+.047*v)
    footADJ+=ease(-contact_angle,.01,.229)*.049
    hinge=1.-release*(1.-ease(f['phase'],.543-.184*v,.678-.161*v))*ease(contact_angle,.05,.265)
    if getattr(a,'running_mode',None)=='kinetic':
        hinge=mix(hinge,1.,v)
    free0=ease(f['lift'],.002,.045)
    free=.20*locked+.80*free0
    h,z=rocker(f['p'],f['toe'])
    turns=mv(ry(f['yaw']),EZ)
    return dict(u=mv(hip,L[j]),A=length(L[j+1]),B=length(L[j+2]),da=footADJ,
         db=footADJ*hinge,free=free,dz=(.016+.055*v)*locked,dy=(.014+.044*v)*free,
         dk=(.050+.022*v)*(.76+.35*locked),
         fwd=turns,h=h,z=z,raw=f['ank'],p=f['p'],toe=f['toe'],knee=f['bend'])
def patch(a,d,x,base,idx):
    # Latent scales are in metres and radians per unit of coefficient.
    ang=x[:,2+idx]; up=x[:,4+idx]; step=x[:,6+idx]; bend=x[:,8+idx]
    p=d['p']+d['da']*ang;b=d['toe']+d['db']*ang
    h,z=rocker(p,b)
    th=(h-d['h'])+up*d['dy']
    tz=(z-d['z'])+step*d['dz']
    ank=d['raw']+EY*th[:,None]+d['fwd']*tz[:,None]
    knee=d['knee']+d['dk']*bend
    return p,b,ank,knee
def joint_solve(a,feet,hip,steps=5):
    n=len(a.t);v=a.runs
    fore=mv(a.R,EZ)
    dy=(.0075+.005*v)[:,None]*EY
    dz=(.0065+.008*v)[:,None]*fore
    base=a.path.copy()+mv(a.R,V(a.sway,0,a.depth))
    base[:,1]=a.y_info['desired']+a.path[:,1]
    inputs=[prepare(a,f,hip,j) for f,j in zip(feet,(69,83))]
    # When the route supplies a terminal footprint let knee flexion
    # absorb residuals rather than sinking the moving toe back to the floor.
    for f,u in zip(feet,inputs):
        if 'explicit' in f:
            vfree=smooth(f['explicit']*ease(f['lift'],.002,.024),.047*a.p.hz)
            u['dy']*=1.-.624*vfree
            u['dk']*=1.+.73*vfree
            u['dz']*=1.-.33*vfree
        if 'relative_pitch' in f:
            delta=f['roughness']
            u['da']*=.49-.23*delta
            u['db']*=.49-.23*delta
            u['dk']*=1.+.65*delta
            u['dk']*=1.-.68*f.get('flexion_keep',0.)
            u['fwd'][:,1]=f['gradient']
    m=normal_matrix(n,a.p.hz)
    x=np.zeros((n,D))
    tol=(.00073+.0006*v)[:,None]
    A=np.zeros((n,2,D))
    for it in range(steps):
        root=base+dy*x[:,:1]+dz*x[:,1:2]
        bvec=[]
        for k,(f,u)in enumerate(zip(feet,inputs)):
            p,b,ank,knee=patch(a,u,x,base,k)
            limb=ank-root-u['u']
            direction=unit(limb)
            M,N=u['A'],u['B']
            real=np.sqrt(M*M+N*N+2*M*N*np.cos(knee))
            err=length(limb)-real
            A[:,k,0]=-dot(direction,dy)
            A[:,k,1]=-dot(direction,dz)
            forward=dot(direction,u['fwd'])
            eps=.00025
            h1,z1=rocker(p+u['da']*eps,b+u['db']*eps)
            h0,z0=rocker(p-u['da']*eps,b-u['db']*eps)
            A[:,k,2+k]=((h1-h0)*direction[:,1]+(z1-z0)*forward)/(2*eps)
            A[:,k,4+k]=u['dy']*direction[:,1]
            A[:,k,6+k]=u['dz']*forward
            A[:,k,8+k]=(M*N*np.sin(knee)/real)*u['dk']
            bvec.append(dot(A[:,k,:],x)-err)
        y=linear_step(m,A/tol[:,:,None],np.stack(bvec,axis=1)/tol)
        x=mix(x,y,.72 if it<2 else .87)
    root=base+dy*x[:,:1]+dz*x[:,1:2]
    limits=[]
    for k,(f,u) in enumerate(zip(feet,inputs)):
        p,b,ank,knee=patch(a,u,x,base,k)
        # Tiny hinge/input differences at near-straight reach produce visibly large pops.
        # Any remaining sub-mm support discrepancy resolves along the full leg, retaining
        # the smooth two-knee solution instead of a separate frame-by-frame IK clamp.
        knee=limit(knee,.113+.054*v,2.64,.026)
        diff=ank-root-u['u']
        M,N=u['A'],u['B']
        dist=np.sqrt(M*M+N*N+2*M*N*np.cos(knee))
        f['planned']=ank
        f['ank']=root+u['u']+dist[:,None]*unit(diff)
        f['p']=p;f['toe']=b
        f['residual']=length(f['ank']-ank)
        f['newbend']=knee
        h,z=rocker(p,b)
        limits.append(h+f.get('y_under',0.)-f['ank'][:,1])
    floor=np.max(limits,axis=0)
    rise=smooth(.0011*np.logaddexp(0,floor/.0011),a.p.hz*.026)
    root[:,1]+=rise
    for f in feet:f['ank'][:,1]+=rise
    a.adjust=x;a.root=root;a.y_info.update(delta=base[:,1]-root[:,1],lift=rise)
