"""Single-handed props and ordered mid-course decisions.
An apple uses the generic round grasp but has its own profile, orientation
and motion channel. Keep upright cups and passive round objects distinct."""
from moving_palm13 import *
def apple_parts(r):
    ruby=[.833,.136,.087]
    base=[.568,.108,.065]
    top=[.929,.248,.087]
    dark=[.369,.176,.098]
    edge=[.611,.721,.237]
    leaf=[.232,.492,.198]
    values=[(-.984,.0,base),(-1.,.314,base),(-.971,.453,base),(-.842,.64,ruby),
           (-.61,.793,ruby),(-.24,.948,ruby),(.013,.994,ruby),(.207,1.,ruby),
           (.431,.969,ruby),(.674,.852,ruby),(.808,.733,top),(.897,.583,top),
           (.918,.469,top),(.889,.332,ruby),(.79,.182,base),(.716,.0,base)]
    body=turn_part([0.,0.,0.],[[float(a*r),float(b*r),tone]for a,b,tone in values],ruby,detail=31)
    stem=cylinder([.022*r,.913*r,.023*r],r*.046,r*.397,dark,xyz(.133,.0,-.239),11)
    blade=[[v*r,u*r,c]for v,u,c in [(-.347,.0,edge),(-.276,.073,leaf),(-.143,.117,leaf),(.0,.111,leaf),(.22,.057,edge),(.297,.0,edge)]]
    return [body,stem,turn_part([-.187*r,1.103*r,.114*r],blade,leaf,xyz(-.327,-.21,1.283),13)]
def as_field(q):
    original={};items=[]
    for n,v in enumerate(q.parcels):
        key=Parcel(**v)if isinstance(v,dict)else v
        if key.kind=='apple':
            original[n]=key
            key=replace(key,kind='orange',name=key.name or '红苹果'+str(n+1))
        items.append(key)
    return replace(q,parcels=items),original
def mount_apples(a,original):
    for f in a.trips:
        if f.idx not in original:continue
        cfg=original[f.idx]
        n=item_name(f)
        obj=next(i for i in a.scene['objects']if i['name']==n)
        rot=f.rotation
        if f.got:
            h=a.r[wrist(f.s)]
            i=f.incoming.touch
            out=h@tr(h[i])
            rot=np.broadcast_to(ID,out.shape).copy()
            rot[i:]=out[i:]
            if f.placed:
                j=f.outgoing.touch
                rot[j:]=rot[j]
        obj.update(object_motion(n,a.t,f.center,rot,apple_parts(f.item.radius)))
        f.rotation=rot;f.actual_kind='apple'
    return a
def carry_order(q,debug=False,*,models=None,route=actual):
    original=ErrandArc(**q)if isinstance(q,dict)else q
    p,apples=as_field(original)
    # A destination change is allowed after taking a prop and before
    # letting it go. Obsolete tables remain part of the visible room.
    changes=changes_of(p)
    seq=parcels(p)
    x,a=route(replace(p,changes=()),True,models=models)
    tables={point_id(f.outgoing):f.outgoing for f in a.trips if f.outgoing}
    timeline=a.events[:]
    notes=[]
    for u in changes:
        changed=list(seq)
        changed[u.index]=replace(seq[u.index],finish=u.finish)
        try:
            _,new=route(replace(p,parcels=changed,changes=()),True,models=models)
        except ValueError as exc:
            if str(exc)not in ('placement must stay on the same hand side','the two locations are too close for this handover'):
                raise
            notes.append(dict(time=u.at,idx=u.index,accepted=False,message='换位置不合适'))
            continue
        for f in new.trips:
            if f.outgoing:tables[point_id(f.outgoing)]=f.outgoing
        label,v=towards(a,new,u)
        if v is not None:
            a=v;seq=changed
            timeline=[e for e in timeline if e[1]<=u.at]+[e for e in a.events if e[1]>u.at]
            x=fixq(from_world(a.root,a.r))
            x[:,[0,2]]=a.base[:,[0,2]]
            if not a.changed:
                for j in [1,69,70,71,72,83,84,85,86]:
                    pos=3+index[j]*4
                    x[:,pos:pos+4]=a.base[:,pos:pos+4]
        notes.append(dict(time=u.at,idx=u.index,accepted=v is not None,message=label))
    used={point_id(f.outgoing)for f in a.trips if f.outgoing}
    for marker,g in tables.items():
        if marker not in used:a.scene['blocks'].extend(table_at(a,g))
    a.events=sorted(timeline+[[m['message'],round(float(m['time']),5)]for m in notes],key=lambda e:e[1])
    a.revisions=notes
    mount_apples(a,apples)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid carry')
    return (x,a)if debug else x
