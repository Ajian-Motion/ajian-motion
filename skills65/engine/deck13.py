"""Procedural roof courses. Scene coordinates follow the same rigid transforms
as the hands, edges and rests. No environment, trajectory or mesh is imported.
"""
from kin12 import *
from blocks12 import box

def plates(record,width):
    a=record.actor
    s=a.scene
    deck=s['blocks']
    if a.kind=='Treads':
        from treads13 import geometry
        return geometry(record,width)
    if a.kind=='Rail':
        lip=s['obstacle'][1]
        return lip,lip,deck[-4:],'ridge'
    if a.kind=='Leap':
        if a.params.kind=='bar':
            return 0.,0.,deck[-2:],'rail'
        return .0,a.params.width,[],'void'
    if a.kind=='Ladder':
        return .132,.132,deck[-(8+a.params.rungs):],'steps'
    if a.kind=='Shelter':
        return .0,.0,deck[-8:],'wall'
    return .0,.0,[],'fall'

def basepieces(q,lo,hi,xm,width,top,order,near,far,accent,shade,bottom):
    if hi<lo+.05:raise ValueError('invalid roof')
    z=(lo+hi)*.5;depth=hi-lo
    base=max(.164,top-bottom)
    chalk=[.867,.857,.79] if order%2==0 else [.853,.858,.788]
    line=[.719,.776,.714]
    air=[.584,.685,.642]
    # Offset the capping plates by under a millimetre to avoid coplanar
    # overlap at corners. All collision planes remain at their input levels.
    y=top+(order%6)*.000276
    block=[box([xm,y-.043,z],[width,.086,depth],chalk),
           box([xm,y-.078-.053,z],[width-.027,.106,depth-.03],shade),
           box([xm,y-.125-.5*base,z],[width-.039,base,depth-.043],air)]
    for side in (-1,1):
        if (side==-1 and near)or(side==1 and far):
            dz=lo if side==-1 else hi
            block.append(box([xm,y+.001,dz-side*.066],[width-.021,.0024,.069],accent))
            block.append(box([xm,y-.036,dz-side*.0062],[width-.013,.076,.021],accent))
            for u in [-1.,1.]:
                block.append(box([xm+u*(width*.5-.186),y+.001,dz-side*.152],[.042,.0025,.173],accent))
            if base>.458:
                for u in np.arange(-width*.5+.298,width*.5-.018,.822):
                    yy=y-.163
                    block.append(box([xm+u,yy-base*.494,dz-side*.023],[.03,base*.975,.032],shade))
        x=xm+side*(width*.5-.047)
        block.append(box([x,y+.00085,z],[.036,.0018,depth-.003],line))
    n=max(1,round(depth/.86))
    for p in np.linspace(lo,hi,n+1)[1:-1]:
        block.append(box([xm,y+.00047,p],[width-.016,.0013,.006],line))
    return block

def roof(x,a):
    q=a.p
    # The scene remains a list of compact primitive blocks, shared between
    # the live viewer and its export. A non-axis-aligned route is not a
    # 1-D heightfield, so do not claim it has global ledge coordinates.
    blocks=[];mapping=[];ink=[.386,.543,.514];gold=[.855,.633,.392]
    base_height=min([r.loc[1]+min(.0,r.actor.level)for r in a.routes])-.79
    clips=[0]+[w.joint for w in a.windows]+[len(x)-1]
    count=0
    for i,r in enumerate(a.routes):
        items=[]
        entry=r.loc;turn=r.turn;actor=r.actor
        lip,end,props,shape=plates(r,q.width)
        hi=actor.level
        # Include approach and exit in their own local bearing. A route
        # may depart almost perpendicular to the ladder or approach.
        path=mv(ry(-turn),x[clips[i]:clips[i+1]+1,:3]-entry)
        split=np.clip(round((.5*(actor.begin+actor.end))*a.hz)+r.start-clips[i],1,len(path)-1)
        left=path[:split];right=path[split:]
        def build(piece,start,stop,y,near,far):
            nonlocal count
            out=max(.0,float(max(piece[:,0])))
            inside=min(.0,float(min(piece[:,0])))
            low=min(-q.width*.5,inside-1.059)
            high=max(q.width*.5,out+1.059)
            width=high-low
            items.extend(basepieces(q,start,stop,(low+high)*.5,width,y,count,near,far,gold,ink,base_height-entry[1]))
            count+=1
        low=float(np.min(left[:,2]))-(1.597 if not i else .869)
        high=float(np.max(right[:,2]))+(1.89 if i==len(a.routes)-1 else .87)
        if shape=='wall' or (shape!='void'and not hi):
            build(path,low,max(high,end+1.62),.0,False,False)
        else:
            build(left,low,lip,.0,False,shape=='void'or shape=='fall'or(shape=='flights'and hi<0))
            build(right,end,max(high,end+1.3),hi,shape=='void'or shape=='steps'or(shape=='flights'and hi>0),False)
        if shape=='steps':
            # Facade above the approach. Leave the climbing side readable.
            for center in [-1.124,1.124]:
                items.append(box([center,.5*hi,.128],[.078,max(.2,hi-.213),.043],ink))
        items+=props
        for b in items:
            cx=mv(ry(turn),np.asarray(b['c']))+entry
            blocks.append(box(cx,b['size'],b['rgb'],b.get('turn',.0)+turn))
        mapping.append(dict(form=shape,top=float(entry[1]),after=float(entry[1]+hi),
             origin=np.round(entry,6).tolist(),direction=round(float(turn),7),edge=[round(float(lip),6),round(float(end),6)]))
    return dict(kind='course',name='屋顶走廊',blocks=blocks,anchors=mapping)
def follow(root,h,lead=.04):
    n=min(len(root)//3,max(round(.69*h),21));dt=1./h
    k=min(n,max(1,round(h*.175)))
    dv=np.arange(1,n+1)[:,None]
    pre=root[0]+(root[0]-root[k])*(dv[::-1]/k)
    post=root[-1]+(root[-1]-root[-1-k])*(dv/k)
    padded=np.r_[pre,root,post]
    pos=smooth(padded,.153*h)
    speed=np.gradient(pos,axis=0)*h
    pos[:,[0,2]]+=speed[:,[0,2]]*lead
    level=.849+(smooth(padded[:,1],.144*h)-.864)
    pos[:,1]=level
    return pos[n:-n]
