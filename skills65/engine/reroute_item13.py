"""I8 | Respond to a changed destination while the item is in hand.
The switch affects only the future. The old and new table are both
visible in the same world before and after the new instruction.
"""
from travel_cup13 import *
from hold_axis13 import coupled_frame

@dataclass
class PlaceChange:
    at:float
    finish:object=None
    index:int=0

@dataclass
class ErrandPlus(Errand):
    changes:tuple=()

def spec(item):
    if isinstance(item,PlaceChange):return item
    if not isinstance(item,dict):raise ValueError('a change needs at, index and finish')
    return PlaceChange(**item)
def changes_of(q):
    updates=sorted([spec(x)for x in q.changes],key=lambda x:x.at)
    if len(updates)>6:raise ValueError('too many changes in one route')
    for u in updates:
        if not (0<=u.index<len(q.parcels) and 0.<u.at<q.seconds):raise ValueError('invalid item index or decision time')
        if type(u.index)is not int:raise ValueError('integer index required')
        mark(u.finish)
    return updates
def point_id(goal):
    return tuple(float(round(x,5))for x in goal.point)
def by_index(a,index):return next(f for f in a.trips if f.idx==index)
def visible(a,at):
    return {f.idx:(f.got and a.t[f.incoming.touch]<=at, f.placed and a.t[f.outgoing.touch]<=at)
         for f in a.trips}
def state_at(old,new,at):
    # Do not retroactively change a pickup or a placement.
    return visible(old,at)==visible(new,at)
def towards(old,new,u):
    f=by_index(old,u.index);g=by_index(new,u.index)
    if f.placed and old.t[f.outgoing.touch]<=u.at:return '已经放下',None
    if not f.got or old.t[f.incoming.touch]>u.at-.058:return '物品尚未在手',None
    if f.placed and old.t[f.outgoing.touch]-u.at<.115:return '即将放下',None
    if not g.got or not state_at(old,new,u.at):return '保留原计划',None
    if u.finish is not None:
        if not g.placed:return '新位置够不到',None
        if new.t[g.outgoing.touch]-u.at<.339:return '新位置来不及',None
    # The step is shared. The elbow and neck turn toward the new goal
    # while the object continues to follow the same set of fingers.
    width=.349
    if f.placed:
        width+=.051*ease(f.outgoing.depth,.15,.8)
    if g.placed:
        width=min(width,.887*(new.t[g.outgoing.touch]-u.at))
    coupled_frame(old,new,u.at,width)
    a=keep_support(update_path(old,new,u.at,width),u.at,width)
    if not state_at(old,a,u.at):return '保持原动作',None
    if not by_index(a,u.index).got:return '保留原计划',None
    room(a)
    return ('换一个位置'if u.finish is not None else'继续拿着'),a

def redirected(q,debug=False,*,models=None):
    q=ErrandPlus(**q)if isinstance(q,dict)else q
    orders=changes_of(q)
    packs=parcels(q)
    x,initial=distribute(q,True,models=models)
    tables={point_id(f.outgoing):f.outgoing for f in initial.trips if f.outgoing}
    timeline=initial.events[:]
    log=[]
    for change in orders:
        k=change.index
        changed=list(packs)
        changed[k]=replace(packs[k],finish=change.finish)
        _,new=distribute(replace(q,parcels=changed),True,models=models)
        for f in new.trips:
            if f.outgoing:tables[point_id(f.outgoing)]=f.outgoing
        message,a=towards(initial,new,change)
        at=change.at
        if a is not None:
            initial=a
            packs=changed
            timeline=[e for e in timeline if e[1]<=at]+[e for e in a.events if e[1]>at]
            x=fixq(from_world(a.root,a.r))
            x[:,[0,2]]=a.base[:,[0,2]]
            if not a.changed:
                for j in [1,69,70,71,72,83,84,85,86]:
                    loc=3+index[j]*4
                    x[:,loc:loc+4]=a.base[:,loc:loc+4]
        log.append(dict(time=at,idx=k,accepted=a is not None,message=message))
    kept={point_id(f.outgoing)for f in initial.trips if f.outgoing}
    for uid,d in tables.items():
        if uid not in kept:initial.scene['blocks'].extend(table_at(initial,d))
    initial.events=sorted(timeline+[[e['message'],round(float(e['time']),5)]for e in log],key=lambda t:t[1])
    initial.revisions=log
    if not np.isfinite(x).all():raise ValueError('nonfinite body')
    return (x,initial)if debug else x
