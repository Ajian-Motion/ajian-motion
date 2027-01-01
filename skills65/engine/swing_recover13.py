"""Generate the swing after a landing with the same contact times and root clock."""
from kin12 import *
from action12 import envelope
from feet12 import bend_chain
from types import SimpleNamespace as NS
from swing_path13 import swing
def intervals(flag):
    q=np.diff(np.r_[0,flag.astype('i1'),0])
    return zip(*[np.where(q==k)[0]for k in [1,-1]])
def contact(p,r,j,t,h,plane):
    marker=ground(p,r,j)
    speed=length(np.gradient(smooth(marker,h*.016),t,axis=0))
    height=marker[:,:,1]-plane
    slow=speed+np.maximum(height-.023,.0)*15.
    active=(slow.min(1)<.815)&(height.min(1)<.031)
    sections=[(i,j-1)for i,j in intervals(active)if j-i>=max(2,h*.055)and t[j-1]>.025]
    return sections,height.min(1)
def rephase(p,r,j,goal):
    hip=j-2
    A=length(L[j-1]);B=length(L[j])
    a=p[hip];g=p[j]
    c=unit(g-a)
    k=p[j-1]-a
    old=unit(k-c*dot(c,k)[:,None])
    hint=mv(align(c,unit(goal-a)),old)
    new,sole=bend_chain(a,goal,hint,A,B)
    r[hip]=align(k,new-a)@r[hip]
    r[hip+1]=align(g-p[hip+1],sole-new)@r[hip+1]
def key_motion(x,r,j,m):
    y=fixq(from_world(x[:,:3].copy(),r))
    out=x.copy()
    for k in (j-2,j-1,j,j+1):
        off=3+4*index[k]
        data=y[:,off:off+4]
        orig=x[:,off:off+4]
        use=np.where((dot(data,orig)<0)[:,None],-data,data)
        out[m,off:off+4]=use[m]
    return fixq(out)
def repair_arc(x,a,coeff=None,how=1):
    p,r=fk(x);h=a.hz
    t=a.t-a.landing
    j=71 if a.p.left else 85
    intervals0,low=contact(p,r,j,t,h,-a.p.drop)
    if len(intervals0)<2:return x
    (i0,i),(n,i3)=intervals0[:2]
    if not -.062<t[i0]<.141 or not .049<t[i]<.286 or not .244<t[n]<.926:return x
    if n-i<h*.128 or n-i<4:return x
    dur=t[n]-t[i]
    tip=p[j];base=p[j-2];u=(t-t[i])/dur
    delta=tip[n]-tip[i];delta[1]=.0
    d=length(delta)
    if d<.32:return x
    f=unit(delta);s=cross(EY,f)*(-1. if j==71 else 1.)
    xbase=smooth(.79*p[1]+.21*p[3],.046*h)
    v=dot(np.gradient(xbase,t,axis=0),f)
    v0=v[(t>t[i]-.097)&(t<t[i]+.049)].mean()
    v1=v[(t>t[n]-.035)&(t<t[n]+.117)].mean()
    args=(d,dur,v0,v1,tip[i,1]+a.p.drop,tip[n,1]+a.p.drop)
    phase=swing(u,args,coeff)
    mask=smoother(u,-.073,.211)*(1.-smoother(u,.738,1.061))
    # A fast push through the first foot needs more heel rise. Keep a slow
    # gathering step compact, even if both landings are from the same height.
    high=ease(v0,1.85,3.448)
    ratio=ease(d,1.,2.07)
    gain=.76 if how==1 else .951 if how==2 else .875
    plan=tip[i]+phase[:,0,None]*delta+phase[:,1,None]*s
    plan[:,1]=mix(tip[i,1],tip[n,1],np.clip(u,.0,1.))+phase[:,2]
    wanted=mix(tip,plan,(gain*mask)[:,None])
    floor=tip[:,1]-low+.0022
    wanted[:,1]+=envelope(floor-wanted[:,1],.027*h,.002)*mask
    m=np.clip(length(tip-base),.16,LEG-.00028)
    M=np.clip(length(wanted-base),.16,LEG-.00028)
    A=length(L[j-1]);B=length(L[j])
    flex=lambda k:np.arccos(np.clip((k*k-A*A-B*B)/(2*A*B),-1.,1.))
    distance=lambda g:np.sqrt(np.maximum(.001,A*A+B*B+2.*A*B*np.cos(g)))
    newang=flex(M)
    aim=phase[:,3]*RAD
    influence=.0 if how==1 else .361 if how==2 else .614
    # This curve is allowed to influence the airborne knee only. Ground
    # targets come from the gait, and remain identical after exchange.
    angle0=mix(newang,aim,mask*influence)
    lo=t[i]-.029-.056*high
    hi=t[n]+.037
    window=smoother(t,lo,t[i]+.079)*(1.-smoother(t,t[n]-.079,hi))
    smoothk=smooth(angle0,.042*h)
    soften=mix(angle0,smoothk,window*.85)
    step=unit(wanted-base)
    corrected=base+step*distance(soften)[:,None]
    floorGap=floor-corrected[:,1]
    corrected[:,1]+=envelope(floorGap,.015*h,.0018)
    final=mix(tip,corrected,window[:,None])
    rephase(p,r,j,final)
    a.return_arc=NS(leg=j,t0=t[i],t1=t[n],d=d,vel=v0,shape=phase,mask=window)
    return key_motion(x,r,j,window>0.)
