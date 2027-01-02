"""Extend a load-bearing upper-body field to the the public skeleton spine and neck.
All inputs and targets independent of the source sequence. Canonicalize load
to right; keep authored look-ahead when the subject turns.
"""
import numpy as np
from am import L,ID,EY,EZ,HZ,RAD,angle,arr,cross,dot,length,unit,align,tr,mv,wrap,xyz,blend,smooth,smoother
from carriage_field import phase_terms,features
from functools import lru_cache
from pathlib import Path
@lru_cache(4)
def load():
    with np.load(Path(__file__).with_name('weights')/'support_column2.npz',allow_pickle=False)as f:return dict(f)
def code(x,forward):
    return np.clip((np.asarray(forward)-.45)/.067,-1.,1.)*x[:,5]
def design(x,method,n,forward):
    u=phase_terms(x[:,0],n)
    v=np.column_stack([features(x,method),code(x,forward)*1.69])
    return (u[:,:,None]*v[:,None,:]).reshape(len(x),-1)
def body_hints(x,depth):
    weights=load()
    q=design(x,int(weights['kind']),int(weights['order']),depth)
    return q@weights['head']
def gentle(v,k):return k*np.tanh(v/k)
def predict_frame(f):
    """Use a forward grip distance if given. It controls how far the
    user's palm sits along the beam, not a target arm pose."""
    c=f.cmd
    offset=c.offset
    if offset is None:offset=.19 if c.mode=='body' else .206
    reach=offset/(length(L[34])+length(L[35]))
    d=body_hints(f.x,reach)
    if c.kind=='beam' and c.offset is not None:
        neutral=body_hints(f.x,.45)
    if f.moving.min()<.999:
        from carriage_field import inputs
        still=body_hints(inputs(np.arange(16)/16.,.94,.735,.0,c.kind),reach).mean(0)
        if c.kind=='beam' and c.offset is not None:
            neutral=f.moving[:,None]*neutral+(1-f.moving[:,None])*body_hints(inputs(np.arange(16)/16.,.94,.735,.0,c.kind),.45).mean(0)
        d=f.moving[:,None]*d+(1-f.moving[:,None])*still
    out=smooth(d,.032*HZ)
    # The previous specialist controls limb and trunk motion. Add only the
    # change estimated from the hand's longitudinal contact. Throttle extreme
    # adjustments and keep the default control compatible with prior outputs.
    if c.kind=='beam'and c.offset is not None:
        delta=smooth(d-neutral,HZ*.033)
        f.y+=c.column*delta[:,16:]
    f.column=out[:,:16]
def angle_pair(z):
    z=unit(z)
    return np.column_stack((np.arctan2(z[:,2],z[:,1]),np.arcsin(np.clip(z[:,0],-1.,1.))))
def vector(u):
    a,b=u.T
    return np.column_stack((np.sin(b),np.cos(b)*np.cos(a),np.cos(b)*np.sin(a)))
def cap_dir(prev,want,maxrad,strength):
    dif=angle(prev,want)
    gain=(1.+(dif/maxrad)**6)**(-1./6.)*strength
    return blend(np.broadcast_to(ID,(len(prev),3,3)),align(prev,want),gain)
def limit_offset(a,b,low,margin):
    theta=np.arccos(np.clip((np.trace(tr(a)@b,axis1=1,axis2=2)-1.)*.5,-1,1))
    excess=np.maximum(theta-low*RAD,0.)
    keep=1.-(excess-gentle(excess,margin*RAD))/np.maximum(theta,.001)
    return blend(a,b,keep)
def orient(a,B,target,look,level):
    """Shift vertebrae without rotating existing wrist or foot targets.
    level is independent of gait. Call before assigning any hand constraints.
    """
    r=a.r
    n=len(B)
    level=arr(level,n)
    old=r[3].copy()
    stem=unit(mv(old,L[4]))
    full=mv(B,vector(target[:,:2]))
    d=cap_dir(stem,full,.452,level)
    r[3]=d@old
    # Part of the change is compensated at the lumbar joint, leaving
    # the chest and neck two degrees of freedom without moving the feet.
    v=mv(r[2],L[3]);u=mv(old,L[6]+L[32])*.5
    counter=unit(v-.68*(mv(d,u)-u))
    r[2]=cap_dir(unit(v),counter,.136,np.ones(n))@r[2]
    r[3]=limit_offset(r[2],r[3],.483/RAD,6.3)
    direction=unit(mv(r[4],L[5]))
    neck=unit(mv(B,vector(target[:,2:4])))
    r[4]=cap_dir(direction,neck,.684,level)@r[4]
    r[4]=limit_offset(r[3],r[4],19.7,6.3)
    aim=mv(tr(B),mv(r[5],EZ))
    angles=np.column_stack([-np.arcsin(np.clip(aim[:,1],-1.,1.)),np.arctan2(aim[:,0],aim[:,2])])
    delta=wrap(look-angles)
    gaze=delta/(1.+(delta/np.array([.397,.397]))**4)**.25*level[:,None]
    r[5]=B@xyz(gaze[:,0],gaze[:,1],0.)@tr(B)@r[5]
    r[5]=limit_offset(r[4],r[5],23.1,7.5)
def adjust(a,f):
    c=f.cmd
    raw=f.column
    W=load()['convert']
    an=smooth(raw@W[1:]+W[0],.026*HZ)
    an[:,1::2]*=c.side
    # The estimate of head pitch is useful, gaze direction may remain task-driven.
    look=raw[:,10:12].copy()
    look[:,1]=c.side*(.528*look[:,1]+.149*f.turn)
    level=c.column*min(1.,1.09*c.blend)
    B=f.ctx.B
    front=angle_pair(mv(tr(B),.5*(a.at(7)+a.at(33))-a.root))[:,0]
    stem=angle_pair(mv(tr(B),a.at(2)-a.root))[:,0]
    lean=wrap(.74*f.column[:,0]+.26*f.y[:,0]-front)
    rel=smooth(lean,.107*HZ)
    bias=smooth(stem-front,.156*HZ)
    # Lean has already been applied to the lumbar area. Share the remaining
    # longitudinal correction with the pelvis when the runner is bent too far.
    adjust=gentle(np.minimum(rel+.023,0.)*1.358-.295*np.maximum(bias-.048,0.),.238)*level
    target_yaw=a.heading
    if np.max(abs(adjust))>.002:
        a.support(heading=f.ctx.theta/RAD,pitch=adjust/RAD)
        a.heading=target_yaw
    orient(a,B,an,look,level)
