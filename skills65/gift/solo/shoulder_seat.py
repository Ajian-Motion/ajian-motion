"""the public skeleton fit for the shoulder support point. Inference uses joint geometry only."""
import numpy as np
from am import HZ,EX,EY,EZ,RAD,L,unit,align,mv,tr,dot,smooth,V
from functools import lru_cache
from pathlib import Path
@lru_cache(3)
def model(column=False):
    path=Path(__file__).resolve().parent/'weights'/('shoulder_line.npz'if column else 'shoulder_place.npz')
    with np.load(path,allow_pickle=False)as z:return dict(z)

def structure(a,f,R):
    c=f.cmd;s=c.side;j=33 if s>0 else 7
    n=len(R)
    sh=a.at(j)
    orient=tr(R)
    radius=c.radius if c.kind=='beam'else .116
    mirror=np.array([s,1.,1.])
    def local(v):return mv(orient,v)*mirror
    # Local position of jaw and temple proxies, freely rotating clavicle,
    # thorax up, and hand-side elbow guide prior to the hand solve.
    head=local(a.at(5)-sh)
    jaw=local(a.at(5)+mv(a.r[5],[0.,.014,.047])-sh)
    temple=local(a.at(5)+mv(a.r[5],[s*.067,.023,.0])-sh)
    look=local(mv(a.r[5],EZ))
    spine=local(mv(a.r[3],EY))
    collar=local(a.at(j)-a.at(j-1))
    hand=local(mv(f.ctx.B,f.y[:,14:17]*mirror))
    span=local(a.at(j)-a.at(3))
    x=np.column_stack([np.full(n,radius),head,jaw,temple,look,spine,collar,hand,span,R[:,1,2]])
    return x
def basis(z,mode):
    if mode==0:return z
    inside=[0,1,2,4,5,7,8,10,11,13,14,16,17,19,20,22,23,25]
    p=z[:,inside]
    rest=np.column_stack([z,p*p,np.abs(p),z[:,:1]*p])
    if mode==1:return rest
    i,j=np.triu_indices(len(inside),1)
    return np.column_stack([rest,p[:,i]*p[:,j]])
def features(x,scale):
    s=(x-scale[0])/np.maximum(scale[1],.0001)
    return np.clip(s,-4.,4.)
def infer(x,m):
    z=features(x,m['stats'])
    v=basis(z,int(m['kind']))
    return v@m['beta']+m['y0']
def seat(a,f,R,center):
    c=f.cmd;s=c.side
    x=structure(a,f,R)
    target=infer(x,model(getattr(c,'column',0.)>0.))
    j=33 if s>0 else 7
    sh=a.at(j);radius=x[:,0]
    # No instantaneous jumps when a new support point becomes dominant.
    xlim=np.clip(target[:,0],.014,.139)
    ylim=np.clip(target[:,1],radius+.006,radius+.071)
    local=smooth(V(xlim*s,ylim,.0),.061*HZ)
    return smooth(sh+mv(R,local),.0184*HZ)
