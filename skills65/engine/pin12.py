"""Analytic two-link control with a whole-sequence solve.
Inputs and outputs are world-space metres. Preserve existing twists when requested.
The same low-dimensional least squares is usable outside rhythmic walking.
"""
import numpy as np
from kin12 import *
from couple12 import linear_step
from scipy.ndimage import gaussian_filter1d

def bands(n,hz,response):
    response=np.asarray(response);m=len(response)
    N=m*n
    band=np.zeros((2*m+1,N));band[0]=1.
    for k,stencil in [(1,[1,-1]),(2,[1,-2,1])]:
        factor=1. if k==1 else .87
        weights=np.tile((response*hz*factor)**(2*k),n-k)
        for i,v in enumerate(stencil):
            for j in range(i,len(stencil)):
                band[(j-i)*m,i*m:i*m+len(weights)]+=weights*v*stencil[j]
    return band
def block_solve(b,A,target,eps):
    from scipy.linalg import solveh_banded
    A=A/eps
    target=target/eps[:,:,0]
    n,k,m=A.shape
    H=A.swapaxes(1,2)@A
    lhs=b.copy()
    for i in range(m):
        lhs[i].reshape(n,m)[:,:m-i]+=np.diagonal(H,i,1,2)
    rhs=np.einsum('nkm,nk->nm',A,target)
    return solveh_banded(lhs,rhs.ravel(),lower=True,overwrite_ab=True,overwrite_b=True,check_finite=False).reshape(n,m)

def line(start,mid,tip):
    d=unit(tip-start)
    a=unit(mid-start)
    n=a-d*dot(a,d)[...,None]
    return d,unit(n),angle(mid-start,tip-mid)
def project_limb(start,distal,hint,l1,l2):
    d=distal-start
    a=unit(d)
    b=unit(hint-a*dot(hint,a)[...,None])
    u=np.clip(length(d),abs(l1-l2)+.00005,l1+l2-.00005)
    m=(l1**2-l2**2+u**2)/(2*u)
    v=np.sqrt(np.maximum(0.,l1**2-m**2))
    middle=start+m[...,None]*a+v[...,None]*b
    end=start+u[...,None]*a
    return middle,end

def replace_chain(r,j,base,tip,pole,facing=None):
    b=L[j+1];l=L[j+2]
    k,t=project_limb(base,tip,pole,length(b),length(l))
    u=r[j] if facing is None else facing
    v=r[j+1] if facing is None else facing
    r[j]=align(mv(u,b),k-base)@u
    r[j+1]=align(mv(v,l),t-k)@v
    return k,t

def leg_state(p):
    res={}
    for j in [69,83]:
        _,pole,bend=line(p[j],p[j+1],p[j+2])
        res[j]=dict(target=p[j+2].copy(),pole=pole,bend=bend)
    return res

def feet_project(root,r,state,hz,amount=1.,hipflex=(.006,.019,.008),knee=.13,bounds=(.112,2.622),iterations=6,smooth_s=.046):
    """Fit both legs at once. Uses the curvature of the *correction*, so a fast
    movement remains fast. Supply contact masks to preserve only planted points.
    'free' permits a small adjustment to the requested moving ankle position.
    """
    n=len(root);limit=np.broadcast_to(np.array(amount),(n,)).astype(float)
    target=np.stack([state[j]['target'] for j in [69,83]],axis=1)
    thigh=np.stack([mv(r[1],L[j])for j in [69,83]],1)
    hips=root[:,None]+thigh
    A=np.asarray([length(L[j+1])for j in [69,83]])
    B=np.asarray([length(L[j+2])for j in [69,83]])
    a=A*A+B*B
    b=A*B
    prior=np.stack([state[j]['bend'] for j in [69,83]],axis=1)
    sigma=knee*np.ones_like(prior)
    free=np.column_stack([np.broadcast_to(state[j].get('free',.08),(n,)) for j in [69,83]])
    soft=np.maximum(0.,free)*.043+.00016
    width=np.asarray(hipflex)
    band=bands(n,hz,np.array([1.2,1.,1.26,.85,.85,.93,.93])*smooth_s)
    jac=np.zeros((n,2,7))
    jac[:,0,5]=soft[:,0];jac[:,1,6]=soft[:,1]
    x=np.zeros((n,7));eps=np.full((n,2,1),.00039)
    for it in range(iterations):
        d=target-(hips+(x[:,:3]*width)[:,None,:])
        th=prior+x[:,3:5]*sigma
        lower,upper=bounds
        actual=np.sqrt(a+2*b*np.cos(th))
        err=length(d)+soft*x[:,5:]-actual
        jac[:,:,:3]=-unit(d)*width
        g=sigma*b*np.sin(th)/actual
        jac[:,0,3]=g[:,0]
        jac[:,1,4]=g[:,1]
        z=block_solve(band,jac,np.einsum('nki,ni->nk',jac,x)-err,eps)
        x=mix(x,z,.68 if it<3 else .89)
        # Prevent a sign flip while retaining curvature at full extension.
        x[:,3:5]=np.maximum(np.minimum((upper-prior)/sigma,x[:,3:5]),(lower-prior)/sigma)
    result=root+x[:,:3]*width*limit[:,None]
    d=target-(result[:,None]+thigh)
    t=prior+x[:,3:5]*sigma
    t=np.clip(t,*bounds)
    th=mix(prior,t,limit[:,None])
    z=np.sqrt(np.maximum(.0001,a+2*b*np.cos(th)))
    actual=result[:,None]+thigh+unit(d)*z[:,:,None]
    for i,j in enumerate([69,83]):
        s=state[j]
        s['achieved']=actual[:,i]
        s['miss']=length(actual[:,i]-s['target'])
        s['achieved_knee']=th[:,i]
        replace_chain(r,j,result+thigh[:,i],actual[:,i],s['pole'],s.get('facing'))
    return result

def mix3(a,b,z):return mix(a,b,np.asarray(z)[...,None])
def mix_all(a,b,u,local=False):
    """World or local orientation blend, per-bone timing."""
    r={0:a[0]}
    for j in ids:
        w=u[j] if isinstance(u,dict)else u
        if local:
            rel=blend(tr(a[par[j]])@a[j],tr(b[par[j]])@b[j],w)
            r[j]=r[par[j]]@rel
        else:r[j]=blend(a[j],b[j],w)
    return r
