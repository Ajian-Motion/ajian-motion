"""Preserve the underlying run during an aborted low reach.
Only the additional body movement is solved. No footstep is retimed."""
from arm_path13 import *
from feet12 import bend_chain
@dataclass
class ReleaseStride(ReachPass):
    return_body:float=.899
    unwind:float=.729
    borrow:float=.69
    release_head:float=.642
    spare_reach:float=.342
    leg_share:float=.764
    def check(self):
        super().check()
        if any(not .0<=q<=1. for q in (self.return_body,self.unwind,self.borrow,self.release_head,self.spare_reach,self.leg_share)):
            raise ValueError('Body release values are fractions')
        return self
def line_of_travel(base,jobs,plan=guide_body):
    a=plan(base,jobs)
    if not base.p.spare_reach:return a
    goals=a.goals
    acting=[]
    for g in goals:
        if not usable(g):continue
        speed=ease(g.speed,1.75,3.316)
        reach=ease(g.depth,.0,.459)
        if speed*reach<.001:continue
        far=ease(g.width,.482,.681)
        weight=speed*reach*base.p.spare_reach*(1.-.44*far)
        acting.append((g,g.depth,g.low,g.live,weight))
    if not acting:return a
    # To avoid a deep bow for a small object at pace, leave a small
    # amount to the arm and make use of the existing contact margin.
    a.pre=base.pre.copy();a.r=base.pre.copy();a.root=base.base[:,:3].copy()
    for g,depth,low,live,w in acting:
        g.depth=depth*(1.-.476*w)
        g.low=low*(1.-.323*w)
    low_step(a)
    anchor_torso(a)
    for g,depth,low,live,w in acting:g.live=live*(1.-.321*w)
    raising(a)
    for g in goals:
        if usable(g):chest(a,g)
    for g,depth,low,live,w in acting:
        g.depth=depth;g.low=low;g.live=live
    aim_pass(a);limit_view(a);opposite(a)
    return a
def release_window(a,at):
    p=a.p
    width=.436+.288*p.unwind
    # Any subsequent hand-off limits how long we can be recovering.
    for f in a.trips:
        for g,done in ((f.incoming,f.got),(f.outgoing,f.placed)):
            if done and g is not None and a.t[g.touch]>at:
                width=min(width,float(a.t[g.touch])-at-.142)
    return width
def straight_leg(a,s,root,pose,b,slot):
    r=a.r
    prev=a.root[slot]
    k=69 if s<0 else 83
    entry=prev+mv(r[1][slot],L[k]);elbow=entry+mv(r[k][slot],L[k+1])
    end=elbow+mv(r[k+1][slot],L[k+2])
    first=root+mv(pose,L[k])
    pole=elbow-entry
    axis=unit(end-entry)
    n=pole-axis*dot(axis,pole)[:,None]
    walk=mv(a.axes[slot],np.array([s*.141,.0,.978]))
    dst=a.body[k+3][slot]-mv(r[k+2][slot],L[k+3])
    strength=ease(length(n),.0012,.023)
    direction=combine(walk,unit(n),strength)
    knee,ankle=bend_chain(first,dst,direction,length(L[k+1]),length(L[k+2]))
    b[k]=align(elbow-entry,knee-first)@r[k][slot]
    b[k+1]=align(end-elbow,ankle-knee)@r[k+1][slot]
    return length(ankle-dst)
def rebalance(a,at,arms):
    p=a.p;h=a.hz;r=a.r
    if not p.return_body or not arms:return
    w=release_window(a,at)
    if w<.224:return
    t=a.t;lo=np.searchsorted(t,at+1.e-10);hi=min(len(t)-3,np.searchsorted(t,at+w))
    if hi-lo<7 or lo<3:return
    long=slice(lo-3,hi+3);use=slice(lo,hi);part=slice(3,-3)
    h0=a.axes[long]
    x0=a.base[long]
    delta=a.root[long,1]-x0[:,1]
    base_p,base_r=fk(x0,False)
    # Remove the running pose before smoothing and restore it afterwards.
    joints=[1,2,3,4,5,6,32]
    actual=np.stack([r[j][long]for j in joints],axis=1)
    initial=np.stack([base_r[j]for j in joints],axis=1)
    R=h0[:,None]
    v=rotvec(tr(R)@actual@tr(initial)@R)
    d=t[long]-at
    amount=max(ease(g.depth,.053,.739)*(.381+.619*g.run)for g in arms)
    if amount<.001:return
    hit=np.clip(.578+.422*amount,.0,1.)
    intensity=p.return_body*hit*ease(amount,.0,.163)
    angle=.039+.077*p.unwind
    scale=min(1.,w/.534)
    angle*=scale
    # Encourage early deceleration rather than completing a cancelled
    # forward lean. Do not change any previously issued sample.
    ease_off=smoother(d,-.014,.138)*(1.-smoother(d,.214,max(.291,w-.048)))
    motion=np.concatenate([v.reshape(len(v),-1),delta[:,None]],axis=1)
    requested=motion*(1.-p.borrow*.367*ease_off[:,None])
    requested[:3]=motion[:3];requested[-3:]=motion[-3:]
    sol=smooth_join(requested,3,len(motion)-3,h,angle,angle*.743)
    blend_y=p.leg_share*intensity
    weight=np.array([p.leg_share,1.,1.,p.release_head,p.release_head,1.,1.])
    generated=v+intensity*weight[None,:,None]*(sol[:,:-1].reshape(v.shape)-v)
    target=R@expv(generated)@tr(R)@initial
    b={j:target[part,i]for i,j in enumerate(joints)}
    root=a.root[use].copy()
    root[:,1]=x0[part,1]+mix(delta[part],sol[part,-1],blend_y)
    # Resolve the small height change against both leg lengths.
    for j in (69,83):
        old=a.body[j+3][use]-mv(r[j+2][use],L[j+3])
        hip=root+mv(b[1],L[j])
        height=np.sqrt(np.maximum(.001,(length(L[j+1])+length(L[j+2])-.0001)**2-length(flat(hip-old))**2))
        root[:,1]-=np.maximum(.0,hip[:,1]-old[:,1]-height)
    legs=[straight_leg(a,s,root,b[1],b,use)for s in (-1,1)]
    # Apply the change to whole arm chains. Preserve hand pronation and
    # all relative digit rotations. The gaze has its own relaxation gain.
    for j in (6,32):
        alter=b[j]@tr(r[j][use])
        for k in range(j+1,j+19):
            b[k]=alter@r[k][use]
    a.root[use]=root
    for j,z in b.items():
        r[j]=r[j].copy()
        r[j][use]=z
    a.calmTrace=NS(delta=delta,new=sol[:,-1],feet=max(float(z.max())for z in legs))
    a.changed=True
def recover_later(old,new,at):
    current=revise(old,new,at)
    arms=[f.incoming for f in current.trips if f.item.cancel==at and f.incoming.abort and f.command is not None and
          usable(f.incoming)and f.incoming.t-at<f.incoming.attack+.142]
    rebalance(current,at,arms)
    return hands(current)
def act(a,f,net):return resolve_arc(a,f,net)
act.prepare=line_of_travel
act.loaded=occupied_hand
def recover_jobs(base,jobs,net):return resolve_jobs(base,jobs,net,act)
def smooth_driver(a,f,net):return act(a,f,net)
smooth_driver.resolve=recover_jobs
smooth_driver.switch=recover_later
def reach_later(q,debug=False,*,models=None):
    return delivery(q,debug,models=models,driver=smooth_driver)
def release_in_stride(p,debug=False,*,models=None,route=reach_later):
    q=ReleaseStride(**p)if isinstance(p,dict)else p
    x,a=carry_order(q,True,models=models,route=route)
    for f in a.trips:
        if f.got and f.incoming.touch>0 and f.weight[f.incoming.touch-1]>.0:
            i=f.incoming.touch
            f.weight[:i]=.0;f.center[:i]=f.incoming.point;f.rotation[:i]=ID
            obj=next(o for o in a.scene['objects']if o['name']==item_name(f))
            obj.update(object_motion(obj['name'],a.t,f.center,f.rotation,obj['blocks']))
    return (x,a)if debug else x
