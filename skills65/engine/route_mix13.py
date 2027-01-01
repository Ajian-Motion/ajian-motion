"""S10 | Pick the action side and a continuous time/space registration
through an entire line. The input specifies action families and distances.
The output carries the body poses and edit decisions made by the solver.
"""
from choose_line13 import *

def choices(q,engine=None,sets=None):
    if engine is None:engine=models()
    if sets is None:sets=variants(q)
    banks=[]
    for a,b,d in zip(sets,sets[1:],q.spacing):
        banks.append([[match(x,y,d,engine)for y in b]for x in a])
    return NS(library=banks,sets=sets,task=q)

def decide(pool,policy='coupled',sides=None):
    q=pool.task
    def allowed(i):
        for k,a in enumerate(pool.sets[i]):
            if sides is None or sides[i]==a.left:yield k
    path={k:(.0,(k,),[])for k in allowed(0)}
    # Retain the best prefix conditioned on the next required lead side.
    # Each join is restricted to the preceding exit / next entry windows.
    for i,lib in enumerate(pool.library):
        layer={}
        for k in allowed(i+1):
            for j,(cost,idx,events)in path.items():
                node=select_join(lib[j][k],policy)
                sub=cost+node.cost
                if k not in layer or sub<layer[k][0]:
                    layer[k]=(sub,idx+(k,),events+[node])
        path=layer
    if not path:raise ValueError('the requested side is unavailable')
    cost,ids0,seams=min(path.values(),key=lambda x:x[0])
    tracks=[row[k] for row,k in zip(pool.sets,ids0)]
    return NS(task=q,total=cost,policy=policy,nodes=seams,takes=tracks,
        indices=ids0,sides=[s.left for s in tracks],
        coarse=sum(c.rough for l in pool.library for r in l for c in r),
        refined=sum(c.evaluated for l in pool.library for r in l for c in r))

def compose_layout(actions):
    positions=[np.zeros(3)]
    turns=[0.]
    starts=[0]
    for node in actions.nodes:
        positions.append(positions[-1]+mv(ry(turns[-1]),node.shift))
        turns.append(turns[-1]+node.yaw)
        starts.append(starts[-1]+node.i-node.j)
    return [NS(loc=z,turn=h,start=b,stop=b+src.n,actor=src,
             x=flatten_heading(src.x,h,offset=z))
            for src,b,z,h in zip(actions.takes,starts,positions,turns)]

def crossfade(A,B,time,short=False):
    # Follow the live bearing of the pelvis and arms, allowing the head
    # to anticipate the route slightly earlier than the centre of mass.
    # All rotations are interpolated locally along the shortest arc.
    weights=np.zeros((len(time),51))
    for group,duration,lag in [
      (ids,.243,-.007),([1,69,70,71,72,83,84,85,86],.213,.0),
      ([4,5],.256,-.024)]:
        w=smoother(time,.0-(.192 if short else duration)+(.0 if short else lag),
                      (.192 if short else duration)+(.0 if short else lag))
        weights[:,[index[k]for k in group]]=w[:,None]
    root=smoother(time,-.192 if short else -.238,.192 if short else .238)
    r=mat(A[:,3:].reshape(len(A),-1,4));s=mat(B[:,3:].reshape(len(B),-1,4))
    shape=blend(r,s,weights)
    return np.column_stack((mix(A[:,:3],B[:,:3],root[:,None]),qtime(quat(shape)).reshape(len(time),-1)))

def regions(a):
    packets=a.routes
    total=packets[-1].stop;h=a.hz
    windows=[]
    for i,(before,after)in enumerate(zip(packets,packets[1:])):
        link=a.plan.nodes[i]
        center=before.start+link.i
        assert center==after.start+link.j
        half=round(.297*h)
        left=center-half;right=center+half+1
        assert max(0,after.start,before.start)<=left<right<=min(before.stop,after.stop,total)
        if windows and left<windows[-1].b:raise ValueError('overlapping requested transitions')
        if before.actor.end+before.start/h>=left/h or after.actor.begin+after.start/h<=right/h:
            raise ValueError('an edit would overwrite an active task')
        windows.append(NS(a=left,b=right,joint=center,span=slice(left,right),
            link=link,k=i,dt=(np.arange(left,right)-center)/h,
            A=before.x[left-before.start:right-before.start],B=after.x[left-after.start:right-after.start],
            level=after.loc[1]))
    return windows

def assemble(a,patch=None):
    total=a.routes[-1].stop
    out=np.empty((total,207))
    a.windows=regions(a)
    pos=0
    for packet,window in zip(a.routes,a.windows):
        assert packet.start<=pos<window.a
        out[pos:window.a]=packet.x[pos-packet.start:window.a-packet.start]
        z=crossfade(window.A,window.B,window.dt)
        if patch is not None:z=patch(z,window,a)
        out[window.span]=z
        pos=window.b
    last=a.routes[-1]
    out[pos:]=last.x[pos-last.start:]
    if not np.isfinite(out).all():raise ValueError('invalid transition')
    return fixq(out)

def labels(a):
    h=a.hz
    parts=[]
    for k,r in enumerate(a.routes):
        s=r.actor
        ts=r.start/h
        events=[]
        for text,instant in s.events:
            t=ts+instant
            if k<len(a.windows)and t>=(a.windows[k].joint/h)-.16:continue
            if k and t<=(a.windows[k-1].joint/h)+.16:continue
            if t>a.t[-1]:continue
            events.append([text,round(t,5)])
        parts+=events
        if k<len(a.windows):parts.append(['接步 '+str(k+1),round(a.windows[k].joint/h,5)])
    return parts

def synthesize(selection,patch=None):
    p=selection.task
    routes=compose_layout(selection)
    a=NS(plan=selection,p=p,routes=routes,hz=p.hz,t=np.arange(routes[-1].stop)/p.hz)
    x=assemble(a,patch)
    a.events=labels(a);a.root=x[:,:3]
    return x,a

def solve_line(q,engine=None,debug=False,patch=None):
    if isinstance(q,dict):q=Line(**q)
    root=choices(q,engine)
    x,a=synthesize(decide(root,q.strategy),patch)
    return (x,a)if debug else x
