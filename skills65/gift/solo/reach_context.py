"""Features from the current rig, normalized in the frame of travel.
A held hand is canonicalized as right-handed. No target poses are used.
"""
import numpy as np
from types import SimpleNamespace as Record
from am import mv,ry,dot,tr,unit,length,L,EZ,HZ,RAD,fk,smooth
from stepbeat import rhythm
from reach_basis import unit as normalize,norm
def wrapped(q):return np.arctan2(np.sin(q),np.cos(q))
def phase_signal(t,lead):
    result=rhythm(t,lead,permit_short=True)
    if result is not None:return result
    slow=rhythm(t*.635,lead,permit_short=True)
    if slow is None:raise ValueError('insufficient visible steps for a recorded stride phase')
    slow.hz*=.635
    return slow
def summarize(p,r,B,s):
    shoulder=unit((p[7]+p[33])*.5-p[1])
    chest=mv(tr(B),shoulder)
    side=mv(tr(B),unit(p[33]-p[7]))
    gaze=mv(tr(B),mv(r[5],EZ))
    leg=norm(L[84])+norm(L[85])
    height=(p[1][:,1]-np.minimum(p[71][:,1],p[85][:,1]))/leg
    pose=np.column_stack([np.arctan2(chest[:,2],chest[:,1]),s*np.arcsin(chest[:,0].clip(-1,1)),
                          s*np.arctan2(-side[:,2],side[:,0]),s*np.arcsin(side[:,1].clip(-1,1)),
                          -np.arcsin(gaze[:,1].clip(-1,1)),s*np.arctan2(gaze[:,0],gaze[:,2]),height])
    arms=[]
    mirror=np.array([s,1.,1.])
    for sign in (s,-s):
        j=7 if sign<0 else 33
        hi=mv(tr(B),p[j+1]-p[j])*mirror
        lo=mv(tr(B),p[j+2]-p[j+1])*mirror
        ac=normalize(hi);bc=normalize(lo)
        flex=np.arccos(np.clip(dot(ac,bc),-1.,1.))
        arms.append(np.column_stack([ac,bc,flex]))
        if sign==s:reach=(hi+lo)/(norm(L[j+1])+norm(L[j+2]))
    return np.column_stack([pose,*arms,reach])
def context(x,side,*,theta=None,speed=None,force_phase=None):
    p,r=fk(x)
    n=len(x);t=np.arange(n)/HZ
    vec=np.gradient(smooth(p[1],.137*HZ),axis=0)*HZ
    path_speed=norm(vec[:,[0,2]])
    if theta is None:
        if np.quantile(path_speed,.3)<.26:raise ValueError('moving support required')
        theta=np.unwrap(np.arctan2(vec[:,0],vec[:,2]))
    theta=np.broadcast_to(theta,(n,)).copy()
    B=ry(theta)
    direction=B[:,:,2]
    if speed is None:
        speed=smooth(path_speed,.138*HZ)
        k=min(n//5,round(.34*HZ))
        speed[:k]=speed[k];speed[-k:]=speed[-k-1]
    turn=smooth(np.gradient(theta)*HZ,.125*HZ)*side
    lead=side*dot(p[85]-p[71],direction)
    clock=force_phase if force_phase is not None else phase_signal(t,lead)
    hz=smooth(clock.hz,.157*HZ)
    # The phase clock is measured from the supplied gait, even if the caller
    # uses a different seed or a pass along a curved path.
    base=summarize(p,r,B,side)
    return Record(side=side,base=base,phase=clock.phase,cadence=hz,confidence=clock.confidence,
                  theta=theta,B=B,velocity=np.broadcast_to(speed,(n,)),turn=turn,t=t,p=p,r=r)
def inputs(ctx,toward):
    value=np.broadcast_to(toward,ctx.t.shape)
    return np.column_stack([ctx.phase,ctx.velocity,ctx.turn,ctx.cadence,value])
