"""Choose a reach preparation and recovery in the runner's stride.
This module plans a transition. The posture comes from the learned field.
"""
from types import SimpleNamespace as Record
import numpy as np
from reach_basis import unit,norm
from am import RAD,HZ
def clamp(f,lo=0.,hi=1.):return np.clip(f,lo,hi)
def smooth5(z):
    z=clamp(z)
    return z*z*z*(10.+z*(-15.+6.*z))
def _blend(a,b,u):return a*(1.-u)+b*u
def _segment(q0,v0,a0,q1,v1,a1,count):
    # Quintic Hermite with boundary velocity and curvature in frame units.
    u=np.linspace(0.,1.,count+1)[:,None]
    delta=q1-q0
    v0=v0*count;v1=v1*count
    a0=a0*count**2;a1=a1*count**2
    c=10.*delta-6.*v0-4.*v1-1.5*a0+.5*a1
    d=-15.*delta+8.*v0+7.*v1+1.5*a0-a1
    e=6.*delta-3.*v0-3.*v1-.5*a0+.5*a1
    return q0+u*(v0+u*(.5*a0+u*(c+u*(d+u*e))))
def _rates(y,i,gamma=.57):
    u=y[i]
    v=(y[i+1]-y[i-1])*.5
    a=(y[i+1]+y[i-1]-2.*u)*gamma
    return u,v,a
def _unit_arms(y):
    return np.column_stack([unit(y[:,:3]),unit(y[:,3:6])])
def _bend(y):
    return np.arccos(np.clip(np.sum(y[:,:3]*y[:,3:6],axis=1),-1.,1.))
def _angles(guide):
    data=[]
    for off in [0,3]:
        q=guide[:,off:off+3]
        data.extend([np.arctan2(q[:,2],-q[:,1]),np.arcsin(clamp(q[:,0],-1.,1.))])
    return np.stack(data,axis=1)
def _rays(raw):
    pair=[]
    for off in [0,2]:
        a=raw[:,off];b=raw[:,off+1]
        pair.append(np.column_stack([np.sin(b),-np.cos(a)*np.cos(b),np.sin(a)*np.cos(b)]))
    return np.column_stack(pair)
def _find(pre,post,pin,period,prefer,hand,angles):
    # Compare transitions against the gait that will actually be used. A long
    # approach with a second unrelated arm pump is undesirable at running speed.
    before=_angles(pre)if angles else pre
    after=_angles(post)if angles else post
    p1,v1,a1=_rates(after,pin,.52)
    minimum=max(7,int(round(HZ*max(.142,.203*period))))
    maximum=min(pin-2,int(round(HZ*min(.741,.777*period))))
    if maximum<minimum:
        if maximum<5:raise ValueError('the reach event needs more space near the clip boundary')
        minimum=maximum
    options=[]
    for n in range(minimum,maximum+1):
        start=pin-n
        p0,v0,a0=_rates(before,start,.394)
        raw=_segment(p0,v0,a0,p1,v1,a1,n)
        p=_rays(raw)if angles else _unit_arms(raw)
        # Check the two joins, including the samples beyond the proposed edit.
        both=np.vstack([pre[start-2:start],p,post[pin+1:pin+3]])
        arm=both[:,:3];low=both[:,3:]
        tip=.222*arm+.199*low
        flex=_bend(both)
        dv=np.diff(both,axis=0)
        da=np.diff(dv,axis=0)
        j=np.diff(da,axis=0)
        vel=norm(np.diff(tip,axis=0))
        growth=norm(tip-tip[-1])
        extra=np.maximum(.0,np.diff(growth)[2:-2])
        speed=np.percentile(norm(dv),90)
        raw_length=np.ones(n+1)if angles else np.minimum(norm(raw[:,:3]),norm(raw[:,3:6]))
        # Soft penalties have physical units (s, radians, m/frame).
        cost=(.037*np.sum((norm(da)/.042)**2)+.028*np.sum((norm(j)/.029)**2)
              +.54*(speed/.219)**2+.73*(np.max(vel)/.071)**2
              +.056*np.sum((vel/.058)**2)+4.*extra.sum()
              +.24*(np.sum(vel)/.94)**2 +.014*n
              +.264*((n/HZ-prefer)/.185)**2)
        cost+=13.*max(0.,.417-raw_length.min())+6.*max(.0,flex.max()-2.497)
        cost+=10.*max(.0,.154-flex.min())+1.6*max(.0,abs(np.diff(flex)).max()-.174)
        # Sweeping through the near hip is possible even with safe endpoints.
        through=(np.exp(-(tip[:,2]/.167)**2)*clamp(-tip[:,1]/.31))
        cost+=11.*np.mean(through*clamp((.069-tip[:,0])/.083))
        if angles:
            # Prevent overshoot into a reversed elbow or an outward shoulder sweep.
            cost+=12.*max(0.,abs(raw[:,1::2]).max()-.81)
            cost+=17.*np.maximum(.0,-.116-(raw[:,2]-raw[:,0])).max()
            cost+=22.*max(.0,norm(dv).max()-.292)
            cost+=42.*max(.0,norm(da).max()-.095)
        options.append((float(cost),start,p))
    score,start,p=min(options,key=lambda a:a[0])
    return start,p,score
def _one(ctx,aim,begin,end,mode):
    n=len(aim);t=ctx.t
    lo,hi=round(begin*HZ),round(end*HZ)
    if not 7<=lo<=hi<=n-8:raise ValueError('contact must lie inside the clip')
    p=clamp(1./np.median(ctx.cadence[lo:hi+1]),.563,1.421)
    old=ctx.base[:,7:13];new=aim[:,7:13]
    if mode=='linear':
        first=max(0,lo-round(HZ*.32));last=min(n-1,hi+round(HZ*.343))
        e=smooth5((t-t[first])/(t[lo]-t[first]))*smooth5((t[last]-t)/(t[last]-t[hi]))
        z=_unit_arms(_blend(old,new,e[:,None]))
        return first,last,z,[0.,0.]
    if mode not in ('stride','polar'):raise ValueError('unknown timing method')
    first,a,c0=_find(old,new,lo,p,.469*p,ctx.side,mode=='polar')
    rev,b,c1=_find(old[::-1],new[::-1],n-1-hi,p,.49*p,ctx.side,mode=='polar')
    last=n-1-rev
    z=old.copy()
    z[first:lo+1]=a
    z[lo:hi+1]=new[lo:hi+1]
    z[hi:last+1]=b[::-1]
    return first,last,z,[c0,c1]
def schedule(ctx,pred,begin,end,mode='stride'):
    n=len(ctx.t);t=ctx.t
    if begin is None and end is None:
        mask=np.ones(n)
        return Record(first=0,last=n-1,phase=mask,torso=mask,guide=pred.matrix[:,7:13],cost=[0.,0.])
    if begin is None or end is None:raise ValueError('use both begin and end in seconds or omit both')
    a,b,u,cost=_one(ctx,pred.matrix,float(begin),float(end),mode)
    left=round(begin*HZ);right=round(end*HZ)
    pre=t[left]-t[a];post=t[b]-t[right]
    mask=smooth5((t-t[a])/pre)*smooth5((t[b]-t)/post)
    chest=smooth5((t-t[a]+.117)/(pre+.097))*smooth5((t[b]-t+.114)/(post+.146))
    return Record(first=a,last=b,phase=mask,torso=chest,guide=u,cost=cost)
