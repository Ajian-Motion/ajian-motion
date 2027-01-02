"""Body controls shared by short actions, groups and long takes.

The clock is 60 samples/s. World Y is up and Z is forward. Angles in these
helpers are in degrees. At authoring time, set the feet before reaching.
"""
import numpy as np
from types import SimpleNamespace as Record
from scipy.interpolate import CubicHermiteSpline, PchipInterpolator
from am import (Body,Rigid,arr,vec,clock,V,ID,EX,EY,EZ,PI,HZ,RAD,L,par,ids,
                tr,mv,length,dot,unit,cross,flat,wrap,yaw,smooth,xyz,ry,degrees,blend,mat,quat,
                ground,fixq,fk,from_world,align,rotvec,expv,alpha,curve,smoother,mix,lin,
                reach12,act,grip12,feet12,set_world_parent,generate)

def phase(t,start=None,end=None,*,rise=.36,fall=None):
    """Smooth contact window. start/end are the fully-on interval."""
    if fall is None:fall=rise
    if rise<=0 or fall<=0 or (start is not None and end is not None and end<start):
        raise ValueError('invalid contact window')
    w=np.ones_like(t,dtype=float)
    if start is not None:w*=smoother(t,start-rise,start)
    if end is not None:w*=1-smoother(t,end,end+fall)
    return w

def ramp(t,start,stop):
    if not start<stop:raise ValueError('empty interval')
    return smoother(t,start,stop)

def guide(t,*marks,through=.45):
    """Blend a monotonic track with secant tangents to pass through intermediate marks.
    Each mark is a (time,value) pair or a (time,value,tangent) triplet.
    Vectors are accepted. The ends are held outside the given interval.
    """
    ts=np.array([p[0]for p in marks],float);v=np.array([p[1]for p in marks],float)
    if len(ts)<2 or (np.diff(ts)<=0).any() or not 0<=through<=1:raise ValueError('expected increasing keys')
    vv=PchipInterpolator(ts,v,axis=0)(ts,1)
    tangent=mix(vv,np.gradient(v,ts,axis=0),through)
    tangent[0]=0.;tangent[-1]=0.
    for i,p in enumerate(marks):
        if len(p)>2:tangent[i]=p[2]
    return CubicHermiteSpline(ts,v,tangent,axis=0)(np.clip(t,*ts[[0,-1]]))

def shift_time(track,lead):
    """Fractional lookahead in seconds on a sampled curve, with held endpoints."""
    n=len(track);k=np.clip(np.arange(n)+np.asarray(lead)*HZ,0.,n-1)
    left=np.minimum(k.astype(int),n-2)
    a=np.asarray(track)
    return mix(a[left],a[left+1],(k-left).reshape((-1,)+(1,)*(a.ndim-1)))

def _soft_rate(v,per_second):
    """Two-sided slope bound without running state."""
    v=np.asarray(v);pace=per_second/HZ
    k=np.arange(len(v))*pace
    lo=np.maximum(np.maximum.accumulate(v+k)-k,np.maximum.accumulate((v-k)[::-1])[::-1]+k)
    hi=np.minimum(np.minimum.accumulate(v-k)+k,np.minimum.accumulate((v+k)[::-1])[::-1]-k)
    return .5*(lo+hi)

def _aim_angle(local,active,limit):
    # Behind the head, turn only partway and let the eyes lead. Choose
    # winding independently for separate requests, including after a turn.
    z=np.zeros(len(active));ind=np.flatnonzero(active>1.e-6)
    if not len(ind):return z
    for ii in np.split(ind,np.flatnonzero(np.diff(ind)>1)+1):
        a=np.unwrap(yaw(local[ii]))
        center=np.median(a[active[ii]>np.max(active[ii])*.64])
        a-=2*PI*np.round(center/(2*PI))
        z[ii]=np.clip(a,-limit,limit)
    return z

def _realign(actor,targets,rot,points,side,spread,ankle_change=None):
    """Restore the two ankle contacts after a pelvis rotation or translation."""
    r=actor.r
    from support_band import support_height
    actor.root[:,1]-=support_height(actor,targets,actor.smooth_support,ankle_change)
    for j,s in ((69,-1),(83,1)):
        origin=actor.at(j);to=targets[j+2];u=unit(points[j+2]-points[j])
        a=points[j+1]-points[j];pole=a-u*dot(a,u)[:,None]
        hint=mv(ry(side+rot*0+s*.10),EZ)
        pole=mv(ry(rot+s*spread),pole)+hint*.004
        knee,ankle=feet12.bend_chain(origin,to,pole,length(L[j+1]),length(L[j+2]))
        for k,a,b in ((j,origin,knee),(j+1,knee,ankle)):
            r[k]=align(mv(r[k],L[k+1]),b-a)@r[k]

def _region(mask,pad=0):
    dx=np.flatnonzero(mask>0)
    if not len(dx):return slice(0,0)
    return slice(max(0,dx[0]-pad),min(len(mask),dx[-1]+pad+1))

class Actor(Body):
    """Editable the public skeleton track with independent contact schedules."""
    smooth_support=True
    def __init__(self,x,pos=(0.,0.,0.),heading=0.):
        super().__init__(x,pos,heading)
        self.targets=[]
        self.aims=[]
        self.travel_yaw=smooth(np.unwrap(self.heading),.18*HZ)
        self.contact_masks={s:np.zeros(self.n)for s in (-1,1)}
    @classmethod
    def make(cls,key,*,at=(0.,0.,0.),facing=0.,**options):
        return cls(generate(key,**options),at,facing)
    def point(self,local,*,root=None,heading=None,drift=.0):
        """Root-relative target, damp high frequency pelvis movement in seconds."""
        o=self.root if root is None else vec(root,self.n)
        theta=self.travel_yaw if heading is None else arr(heading,self.n)*RAD
        return smooth(o,drift*HZ)+mv(ry(theta),local)
    def frame(self,offset=(0.,0.,0.),*,root=None,heading=None,drift=.0,pitch=0.,twist=0.,roll=0.):
        angle=self.travel_yaw if heading is None else arr(heading,self.n)*RAD
        return Rigid(self.point(offset,root=root,heading=heading,drift=drift),ry(angle)@degrees(pitch,twist,roll))
    def support(self,*,down=0.,back=0.,side=0.,pitch=0.,twist=0.,roll=0.,heading=None,spread=0.):
        """Tilt the pelvis while keeping the chest in world space and the shoes in place."""
        n=self.n
        theta=self.travel_yaw if heading is None else arr(heading,n)*RAD
        targets={k:self.at(k).copy()for k in (69,70,71,83,84,85)}
        d=mv(ry(theta),V(arr(side,n),-arr(down,n),-arr(back,n)))
        if not np.isfinite(d).all():raise ValueError('bad support curve')
        self.root+=d
        axis=ry(theta)
        self.r[1]=axis@degrees(arr(pitch,n),arr(twist,n),arr(roll,n))@tr(axis)@self.r[1]
        _realign(self,targets,arr(twist,n)*RAD,targets,theta,arr(spread,n)*RAD)
        self.heading=yaw(mv(self.r[1],EZ))
        return self
    def effort(self,amount,*,sink=.037,back=.028,side=0.,lean=5.,hip=2.,spread=1.,heading=None):
        """Common response to carried weight. The caller chooses the weight timeline."""
        w=arr(amount,self.n)
        self.support(down=w*sink,back=w*back,side=w*side,pitch=w*hip,spread=w*spread,heading=heading)
        return self.torso(bend=lean*w)
    def look_at(self,target,on=1.,*,lead=.04,horizontal=57.,vertical=42.,rate=205.,response=.065,name=''):
        """Distribute tracking over neck and head with safe exit for targets behind."""
        if min(horizontal,vertical,rate)<=0:raise ValueError('expected positive look bounds')
        u=np.clip(arr(on,self.n),0.,1.)
        to=shift_time(vec(target,self.n),lead)
        v=mv(tr(self.r[5]),unit(to-self.at(5)))
        weight=(length(to-self.at(5))>.035)*u
        a=_aim_angle(v,weight,horizontal*RAD)
        pitch=-np.clip(np.arctan2(v[:,1],length(flat(v))),-vertical*RAD,vertical*RAD)
        def clean(a):
            return smooth(_soft_rate(a*weight,rate*RAD),response*HZ)*smoother(weight,0.,.038)
        a=clean(a);pitch=clean(pitch)
        rot=self.r[5].copy()
        for bone,fraction in ((4,.36),(5,1.)):
            self.r[bone]=rot@xyz(pitch*fraction,a*fraction,0.)@tr(rot)@self.r[bone]
        self.aims.append(Record(name=name,target=to,weight=weight))
        return self
    def hold(self,sign,target,*,local=(0.,0.,0.),on=1.,close=None,kind='shaft',axis=EY,
             inward=None,radius=.034,tilt=0.,pole=None,hand=None,refine=2,name='',local_pole=False,axis_mode='auto',solver='auto',touch=None):
        """All geometric arguments except pole/hand use target coordinates for a Rigid.
        on blends the arm, close is finger closure. Rotation matrices are world-space.
        touch optionally identifies physical contact within a longer guided path.
        A hand can stay guided while approaching and withdrawing from an object.
        """
        if sign not in (-1,1):raise ValueError('left = -1 or right = +1')
        n=self.n;w=np.clip(arr(on,n),0,1);c=w if close is None else np.clip(arr(close,n),0,1)
        if not np.any(w):return self
        if isinstance(target,Rigid):
            point=target.point(local);axis=target.direction(axis)
            if inward is not None:inward=target.direction(inward)
            if local_pole and pole is not None:pole=target.direction(pole)
        else:
            point=vec(target,n)
            if local_pole and pole is not None:pole=mv(ry(self.travel_yaw),pole)
        axis=vec(axis,n)
        if not np.all(np.isfinite(point)):raise ValueError('target has nonfinite positions')
        if inward is None:inward=mv(ry(self.travel_yaw),-sign*EX)
        else:inward=vec(inward,n)
        # Solve only the active interval. Restore the exact incoming
        # rotations outside the window even if the solver smooths inputs.
        j=7 if sign<0 else 33;bones=list(range(j,j+18))
        prior={k:self.r[k] for k in bones}
        part=_region(w,8)
        sub=Body.__new__(Body)
        sub.root=self.root[part];sub.n=len(sub.root);sub.r={b:r[part]for b,r in self.r.items()};sub.contacts={}
        sub.heading=self.heading[part];sub.t=self.t[part]
        sub.z=np.zeros(sub.n)
        ap=axis[part];ip=inward[part]
        if hand is None:
            bad=length(cross(ap,ip))<1e-6
            if bad.any():
                if (w[part][bad]>.02).any():raise ValueError('grip normal parallel to axis at active frame: '+str(name))
                good=np.flatnonzero(~bad)
                idx=np.clip(np.searchsorted(good,np.arange(len(ip))),0,len(good)-1)
                ip=ip[good[idx]];ap=ap[good[idx]]
        result=sub.grip(sign,point[part],w[part],c[part],kind,axis=ap,inward=ip,radius=radius,
                        tilt=arr(tilt,n)[part],pole=None if pole is None else vec(pole,n)[part],
                        hand=None if hand is None else np.broadcast_to(hand,(n,3,3))[part],refine=refine,axis_mode=axis_mode,solver=solver)
        for k in bones:
            changed=prior[k].copy()
            mask=w[part]>0
            changed[part][mask]=sub.r[k][mask]
            self.r[k]=changed
        origins=np.zeros_like(point);origins[part]=result.profile.origin
        seq=Record(name=name or kind,sign=sign,kind=kind,solver=result.solver,local=local,goal=point.copy(),origin=origins,active=w.copy(),close=c)
        seq.touch=w.copy() if touch is None else np.minimum(np.clip(arr(touch,n),0.,1.),w)
        if kind=='flat':
            from brace12 import support_plane
            seq.plane=unit(inward)
            seq.local_plane=support_plane(sign).frame[:,2]
        if kind in ('shaft','vessel'):
            seq.rod=unit(axis)
            seq.local_rod=np.broadcast_to(EY,point.shape).copy()
            seq.local_rod[part]=result.profile.axis
        self.targets.append(seq);self.contact_masks[sign]=np.maximum(self.contact_masks[sign],w)
        self.contacts[sign]=seq
        return self
    def grasp(self,obj,*,spacing=.34,height=0.,depth=0.,on=1.,close=None,
              kind='shaft',axis=EY,direction=1.,name='',**kw):
        for sign in (-1,1):
            self.hold(sign,obj,local=V(sign*spacing*.5,height,depth),on=on,close=close,
                     kind=kind,axis=axis,inward=-sign*direction*EX,name=name,**kw)
        return self
    def reports(self):
        for item in self.targets:
            j=9 if item.sign<0 else 35
            pad=self.at(j)+mv(self.r[j],item.origin)
            mask=getattr(item,"touch",item.active)>=.98
            if mask.any():
                delta=length(pad-item.goal)*1000.
                idx=np.flatnonzero(mask)
                report=dict(name=item.name,sign=item.sign,solver=item.solver,frames=len(idx),start=int(idx[0]),end=int(idx[-1]),
                    peak_frame=int(idx[delta[mask].argmax()]),mm=[round(v,3) for v in np.percentile(delta[mask],[50,95,100])])
                if hasattr(item,'rod'):
                    axis=unit(mv(self.r[j],item.local_rod))
                    off=np.arccos(np.abs(dot(axis,item.rod)).clip(0.,1.))/RAD
                    report['rod_deg']=np.round(np.percentile(off[mask],[50,95,100]),3).tolist()
                if hasattr(item,'plane'):
                    normal=unit(mv(self.r[j],item.local_plane))
                    off=np.arccos(dot(normal,item.plane).clip(-1.,1.))/RAD
                    report['plane_deg']=np.round(np.percentile(off[mask],[50,95,100]),3).tolist()
                yield report
