"""Acquire, transport and replace the same object at another world point.
Events are replayed on one prepared path. A change cannot rewrite a frame
before the change or cancel an acquisition already committed.
"""
from retained13 import *
from objects12 import (stand_object,flat_room,stand_table,object_motion,
                       object_tracks,cylinder,box,turn_part,place_parts)

def registration(a,f,g):
    if g is None:return None
    g.grasp=False
    g.touch=g.i
    g.gap=float('inf')
    if f.command is None or not usable(g)or(g.abort and not g.place):return
    d=length(f.actual-g.point)
    phase=np.abs(a.t-g.t)
    h0=d+phase*.077
    h0[phase>.132]=np.inf
    when=int(np.argmin(h0))
    g.touch=when;g.gap=float(d[when])
    g.threshold=(.091+.041*g.run+.021*g.depth)if f.item.vessel else (.129+.062*g.run+.033*g.depth)
    g.grasp=(g.gap<=g.threshold)
    return g.grasp
def hands(a):
    for f in a.trips:
        g=f.incoming;d=f.outgoing
        f.actual=None;f.vertical=None
        if f.command is not None:
            f.actual=holding_point(a.r,a.root,f.s,f.command.shape)
            f.vertical=mv(a.r[wrist(f.s)],f.command.shape.axis)
        f.got=bool(registration(a,f,g))
        f.placed=bool(registration(a,f,d))and f.got
    return a
def simulate(base,jobs,net,driver=arm_motion):
    choose=getattr(driver,'resolve',None)
    if choose is not None:return choose(base,jobs,net)
    a=getattr(driver,"prepare",state)(base,jobs)
    for f in a.trips:
        driver(a,f,net)
    if a.p.occupied!='none':
        side=1 if a.p.occupied=='right'else -1
        if hasattr(driver,'loaded'):driver.loaded(a,side,net)
        else:keep_bottle(a,side)
    return hands(a)
def update_path(old,new,at,seconds=.187):
    # Smooth a switch in local joint space. Inactive limbs keep their
    # current gait, with the foot clock shared across alternatives.
    t=new.t;past=t<=at
    alpha=smoother(t,at,at+seconds)
    root=combine(old.root,new.root,alpha)
    oldL=np.stack([tr(old.r[par[i]])@old.r[i]for i in ids],axis=1)
    newL=np.stack([tr(new.r[par[i]])@new.r[i]for i in ids],axis=1)
    rel=blend(oldL,newL,alpha[:,None])
    new.root=root
    for i,j in enumerate(ids):
        target=new.r[par[j]]@rel[:,i]
        target[past]=old.r[j][past]
        new.r[j]=target
    new.changed=new.changed or old.changed
    return hands(new)
def journey(base,packs,net,driver=arm_motion):
    future=[]
    current={}
    for k,t in enumerate(packs):
        clone=replace(t,cancel=-1.)
        if t.notice<.0:current[k]=clone
        elif t.notice<base.t[-1]:
            future.append((t.notice,0,k))
        else:
            raise ValueError('notice must be inside the shot')
        if t.cancel>=0. and t.cancel<base.t[-1]:future.append((t.cancel,1,k))
    initial=simulate(base,current,net,driver)
    kept=[]
    for at in sorted({it[0]for it in future}):
        change=False
        for stamp,kind,k in sorted(future):
            if stamp!=at:continue
            if not kind:
                current[k]=replace(packs[k],cancel=-1.)
            else:
                found=next((v for v in initial.trips if v.idx==k),None)
                if found and found.got and base.t[found.incoming.touch]<=at:
                    kept.append([k,at]);continue
                current[k]=packs[k]
            change=True
        if change:
            new=simulate(base,current,net,driver)
            initial=getattr(driver,'switch',update_path)(initial,new,at)
    initial.kept=kept
    return initial
def item_name(f):
    names=dict(cup='茶杯',bottle='水瓶',orange='橙子',ball='红球')
    return f.item.name or (names[f.item.kind]+str(f.idx+1))
def object_path(a,f):
    t=a.t;g=f.incoming;d=f.outgoing
    center=np.broadcast_to(g.point,a.root.shape).copy()
    orientation=np.broadcast_to(ID,(len(t),3,3)).copy()
    f.weight=t*.0
    if f.got:
        handover=t[g.touch];ramp=g.run
        # The object stays on the furniture until the hand arrives.
        # The final few centimetres transfer over a short closing interval.
        grab=smoother(t,handover-.014,handover+.061-.023*ramp)
        center=combine(center,f.actual,grab)
        if f.placed:
            end=t[d.touch]
            leave=smoother(t,end-.068+.017*d.run,end+.032)
            center=combine(center,d.point,leave)
            grab*=1.-leave
        f.weight=grab
        if f.item.vessel:
            delta=rotvec(align(EY,f.vertical))
            norm=length(delta)
            tilt=.132 if f.item.kind=='cup'else .276
            amount=np.minimum(1.,tilt/np.maximum(norm,.01))*grab
            orientation=expv(delta*amount[:,None])
    f.center=center;f.rotation=orientation
    v=f.item
    return object_motion(item_name(f),t,center,orientation,stand_object(v.kind,v.radius,v.size_m))
def table_at(a,g):
    angle=a.heading[g.near]+g.s*PI*.5
    position=g.point+.149*mv(ry(angle),EZ)-g.h*EY
    if g.site.height<.019:return []
    height=g.site.height
    if height<.317:
        return place_parts(position,ry(angle),[
            box([.0,.5*height-.011,.0],[.641,height-.021,.391],[.438,.585,.519]),
            box([.0,height-.011,.0],[.653,.022,.409],[.831,.677,.478])])
    return stand_table(position,height,angle,.663,.411)
def room(a):
    p=a.p;t=a.t;v=a.path
    s=flat_room('带物转向',float(v[:,2].min()-2.41),float(v[:,2].max()+2.14),float(np.abs(v[:,0]).max()*2.+4.78))
    a.objects=[]
    if p.occupied!='none':
        side=1 if p.occupied=='right'else -1
        shape=a.carryProfile
        held=holding_point(a.r,a.root,side,shape)
        axis=mv(a.r[wrist(side)],shape.axis)
        orientation=expv(.436*rotvec(align(EY,axis)))
        a.objects.append(object_motion('随身水瓶',t,held,orientation,stand_object('bottle',.033,.177)))
    events=list(a.cues)
    for f in a.trips:
        g=f.incoming;d=f.outgoing
        s['blocks'].extend(table_at(a,g))
        if d:s['blocks'].extend(table_at(a,d))
        a.objects.append(object_path(a,f))
        if usable(g):
            look=max(.0,g.t-g.attack-.383,g.p.notice)
            start=max(.0,g.t-g.attack,g.p.notice)
            if not g.abort or g.p.cancel>look:
                events.append(['视线转向',look])
            if not g.abort or g.p.cancel>start:
                events.append(['伸手',start])
        if f.got:events.append([f.side+'拿起',t[g.touch]])
        elif g.abort:events.append(['取消',g.p.cancel])
        elif getattr(g,'busy',False)or g.blocked:events.append(['手上有东西',g.t])
        else:events.append(['经过',g.t])
        if f.placed:
            events.extend([['看向放置处',max(.0,d.t-d.attack-.334)],['放下',t[d.touch]],['回到摆臂',min(t[-1],d.t+d.leave+.121)]])
        elif f.got and d is not None:
            events.append(['保留手中物品',d.t])
    if len({v['name'] for v in a.objects})!=len(a.objects):raise ValueError('duplicate item labels')
    s['objects']=a.objects
    a.events=sorted([[v,round(float(u),5)]for v,u in events],key=lambda z:z[1])
    a.scene=s
def show_delivery(q,debug=False,*,models=None,driver=arm_motion):
    q=Errand(**q)if isinstance(q,dict)else q
    p=parcels(q)
    way,net=(None,None)if models is None else models
    base=prepare(q,way)
    a=journey(base,p,net,driver)
    room(a)
    x=fixq(from_world(a.root,a.r))
    x[:,[0,2]]=a.base[:,[0,2]]
    if not a.changed:
        for j in [1,69,70,71,72,83,84,85,86]:
            s=3+index[j]*4
            x[:,s:s+4]=a.base[:,s:s+4]
    if not np.isfinite(x).all():raise ValueError('non-finite movement')
    return (x,a)if debug else x
