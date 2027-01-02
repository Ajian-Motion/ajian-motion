"""Whole-step lane assignment for side transport.
Near a lateral crossing, motion towards and away from the travel direction
are distinct. Choose the support order jointly over the proposed steps.
"""
import numpy as np
from am import HZ,RAD,LEG,flat,L,EX,EY,EZ,tr,mv,angle,dot,length,unit,cross,ry,xyz,align,wrap,smooth,smoother
def assign(u,a):
    p=u.p
    # A half-cycle contains the crossing of one ankle and the opposite leg.
    half=np.floor(2*p).astype(int)
    idx=half-half.min();n=idx.max()+1
    tangent=unit(u.v);normal=unit(cross(EY,tangent))
    prior=LEG*mv(u.B,u.state.ankle[:,1]-u.state.ankle[:,0])
    prior_hip=dot(normal,mv(a.r[1],EX))
    gap=smooth(dot(normal,prior),.087*HZ)
    evidence=.806*prior_hip+.324*np.tanh(gap/.134)
    weight=.23+.77*np.sin(2*np.pi*p)**2
    mean=np.bincount(idx,weight*evidence)/np.bincount(idx,weight)
    # At an integer phase, the high-hand-side leg has just swung ahead.
    # Choose the conversion when that landing actually opens the stance.
    nodes=np.flatnonzero(np.r_[True,np.diff(half)!=0])
    projection=dot(tangent,mv(a.r[1],EX))[nodes]*u.c.high*np.where(half[nodes]%2,-1.,1.)
    toll=.832+8.2*(1.-smoother(projection,-.21,.374)) if u.c.crossing else np.full(n,.832)
    scores=np.zeros((n,2));back=np.zeros((n,2),int)
    for i,k in enumerate(mean):
        penalty=np.array([k,-k])
        if i==0:scores[i]=penalty
        else:
            choices=np.array([[0.,toll[i]],[toll[i],0.]])+scores[i-1,:,None]
            scores[i]=choices.min(0)+penalty
            back[i]=choices.argmin(0)
    track=np.zeros(n,int);track[-1]=scores[-1].argmin()
    for i in range(n-2,-1,-1):track[i]=back[i+1,track[i+1]]
    sign=track[idx]*2.-1.
    signed=normal*sign[:,None]
    u.order=sign
    u.clear_normal=signed
    # The body may anticipate the new facing earlier than the foot.
    cur=u.state.waist[:,0]
    orientation=wrap(u.dir-cur+np.where(sign<0.,np.pi,0.))
    delta=np.sign(orientation)*np.maximum(0.,np.abs(orientation)-.662)
    hint=np.tanh(delta/.591)*.491
    hint*=.36+.64*(1.-smoother(np.abs(prior_hip),.242,.617))
    turn=smooth(hint,.144*HZ)
    shift=ry(turn)
    u.adjust=turn
    a.r[1]=shift@a.r[1];a.r[2]=ry(turn*.313)@a.r[2]
    if np.any(abs(turn)>.01):
        # Preserve the visible yoke through a change of the supporting leg.
        a.r[3]=ry(.138*turn)@a.r[3]
    # Anchor of each sole projected along the normal to the travel path.
    # The average side-to-side offset is carried with the load.
    u.bias=smooth(dot(normal,mv(u.B,LEG*(u.state.pelvis+.5*(u.state.ankle[:,0]+u.state.ankle[:,1])))),.19*HZ)
    u.bias=np.clip(u.bias,-.052,.052)
    u.perp=normal
    u.spacing=np.clip(.106+.284*np.abs(gap),.134,.213)
    u.ambiguity=1.-smoother(prior_hip*sign,.06,.69)
def landing(u,s,target):
    current=dot(target-u.lane,u.perp)
    desired=u.bias+s*u.spacing*.5*u.order
    delta=desired-current
    # Give special importance to keeping the feet separate when two training
    # examples disagree on the direction of the cross-step.
    k=.41+.57*u.ambiguity
    return target+u.perp*(k*delta)[:,None]
def correct_height(a,u,feet):
    # Smooth knee curvature in mid-air by inverting the two-bone distance.
    # Fade out before heel strike. Do not drag a planted foot upwards.
    for j,f in zip((69,83),feet):
        A,B=length(L[j+1]),length(L[j+2])
        v=f['ank']-a.root-mv(a.r[1],L[j])
        d2=dot(v,v)
        z=np.arccos(np.clip((d2-A*A-B*B)/(2*A*B),-.99999,.99999))
        filt=smooth(z,1.799)
        gap=2*A*B*(np.cos(filt)-np.cos(z))
        up=-gap/(np.maximum(.422,-v[:,1])*2.)
        w=smoother(f['lift'],.0015,.022)
        change=np.maximum(-.59*f['lift'],.016*np.tanh(up/.016))*w
        f['ank'][:,1]+=change
        f['lift']+=change
def soften_turn(a,u,feet):
    """One simultaneous solution for both leg bends in a short interval.
    During support, vertical changes are shared at the pelvis. A flying foot
    can also correct the last few millimetres of ankle height.
    """
    gain=u.c.soften
    for k in range(2):
        requested=[];room=[];firm=[]
        for j,f in zip((69,83),feet):
            A,B=length(L[j+1]),length(L[j+2])
            v=f['ank']-a.root-mv(a.r[1],L[j])
            total=dot(v,v)
            beta=np.arccos(np.clip((total-A*A-B*B)/(2*A*B),-.99999,.99999))
            target=smooth(beta,1.676 if k==0 else 1.193)
            cap=np.maximum(.03,A*A+B*B+2*A*B*np.cos(target)-np.sum(flat(v)**2,axis=1))
            change=np.sqrt(cap)+v[:,1]
            requested.append(.015*np.tanh(change/.015))
            available=np.sqrt(np.maximum(.01,(A+B-.00186)**2-np.sum(flat(v)**2,axis=1)))+v[:,1]
            room.append(available)
            firm.append(1./(1.+(f['lift']/.014)**4))
        desired=sum(z*w for z,w in zip(requested,firm))/(.284+sum(firm))
        pelvis=smooth(desired,1.264)*gain
        ceiling=np.minimum(.0082,np.minimum(*room))
        pelvis=np.maximum(-.0082,pelvis-.00062*np.logaddexp(.0,(pelvis-ceiling)/.00062))
        a.root[:,1]+=pelvis
        for f,delta,allowed in zip(feet,requested,room):
            # Keep the load-bearing foot fixed. If the physical correction
            # conflicts with the ground, let the other links do the work.
            available=np.minimum(f['lift']*.829,np.maximum(0.,allowed-pelvis))
            band=smoother(f['lift'],.0,.0068)
            adjust=np.maximum(-available,band*(pelvis-gain*delta))
            f['lift']+=adjust;f['ank'][:,1]+=adjust
def improve_air(f):
    # Suppress the step-parameter curvature around liftoff/landing.
    a=f['ank'];weight=smoother(f['lift'],.003,.034)
    x=smooth(a,.02*HZ)-a
    x[:,1]=np.maximum(x[:,1],-.58*f['lift'])
    f['ank']+=x*weight[:,None]
    f['lift']+=x[:,1]*weight
