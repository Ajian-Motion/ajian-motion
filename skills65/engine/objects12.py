"""Local practice furniture and rigid objects. Current source coordinates
are metres +Y up. All colours and shapes are original analytic geometry."""
from blocks12 import *
from kin12 import tr,mv,ry,ID,EY,EX,EZ,unit
GREEN=[.082,.512,.476]
DEEP=[.056,.317,.336]
GOLD=[.928,.667,.311]
GLAZE=[.987,.904,.766]
BROWN=[.69,.444,.268]
WOOD=[.864,.69,.478]
LEG=[.265,.412,.397]
def turn_part(center,profile,tone,spin=None,detail=32):
    q=max(v[1]for v in profile)
    part=box(center,[2.*q,max(x[0]for x in profile)-min(x[0]for x in profile),2.*q],tone,facets=detail,profile=profile)
    if spin is not None:part['rot']=np.asarray(spin).reshape(-1).round(7).tolist()
    return part
def cylinder(center,radius,length,tone,spin=None,n=26):
    h=.5*length
    return turn_part(center,[[-h,.0],[-h,radius],[h,radius],[h,.0]],tone,spin,n)
def round_shape(center,r,scale,tone,spin=None):
    q=np.linspace(-np.pi*.5,np.pi*.5,17)
    return turn_part(center,np.stack([scale*r*np.sin(q),r*np.cos(q)],1).round(6).tolist(),tone,spin,28)
def stand_object(kind,r,h,tone=None):
    if kind=='cup':
        t=tone or GREEN;b=-.579*h;a=b+h
        return [turn_part([0,0,0],[[b,.0,DEEP],[b,.778*r,DEEP],[b+.038*h,.834*r,GLAZE],
              [b+.057*h,.90*r,t],[b+.113*h,.984*r,t],[b+.229*h,r,GLAZE],
              [b+.244*h,r,GOLD],[b+.267*h,r,t],[a-.097*h,r,GOLD],[a-.08*h,r,t],
              [a-.045*h,r,GLAZE],[a-.022*h,1.028*r,GLAZE],[a,.989*r,GLAZE],
              [a,.904*r,[.842,.798,.695]],[a-.051*h,.875*r,[.659,.67,.575]],
              [b+.146*h,.823*r,[.657,.633,.539]],[b+.14*h,.0]],t)]
    if kind=='bottle':
        t=tone or [.19,.497,.706]
        b=-.415*h;a=b+h;v=[.924,.824,.646]
        return [turn_part([0,0,0],[[b,0],[b,.812*r],[b+.026*h,r],[b+.169*h,r,v],[b+.19*h,r,GOLD],
            [b+.209*h,r,v],[b+.447*h,r,t],[b+.66*h,.99*r,t],[b+.707*h,.91*r,t],
            [b+.802*h,.49*r,t],[b+.882*h,.481*r,DEEP],[b+.892*h,.533*r,GOLD],[a-.022*h,.533*r,GLAZE],[a,.459*r,GLAZE],[a,0]],t)]
    if kind in ('orange','ball'):
        t=tone or ([.996,.526,.131]if kind=='orange'else[.879,.316,.245])
        a=[round_shape([0.,0.,0.],r,1.,t)]
        if kind=='orange':
            a.append(cylinder([0.,r*.987,0.],r*.078,r*.187,[.251,.403,.139],n=12))
            a.append(round_shape([.161*r,r*.987,.092*r],r*.195,.383,[.372,.586,.16]))
        return a
    raise ValueError(kind)
def object_offset(kind,r,h):
    return h*.579 if kind=='cup'else h*.415 if kind=='bottle'else r
def flat_room(name='取物',lo=-2.1,hi=3.0,width=5.):
    return ledges([],[0.],lo,hi,width=width,edges=False,name=name)
def place_parts(center,rot,shapes):
    r=np.asarray(rot);p=np.asarray(center);out=[]
    for b in shapes:
        o=np.array(b['rot']).reshape(3,3)if 'rot'in b else ry(float(b.get('turn',.0)))
        t=dict(b)
        t['c']=(mv(r,b['c'])+p).round(6).tolist()
        t['rot']=(r@o).round(6).reshape(-1).tolist()
        out.append(t)
    return out
def stand_table(center,h,az=0.,width=.738,depth=.432):
    y=h-.029;w=width;d=depth
    surf=[box([0.,h-.013,.0],[w,.026,d],WOOD),
          box([0.,h-.032,.0],[w-.007,.014,d-.007],BROWN),
          box([0.,h-.041,.0],[w-.033,.009,d-.033],GOLD)]
    for s in (-1.,1.):
        u=s*(.5*w-.047)
        surf.append(box([u,y-.061,.0],[.052,.061,d-.051],LEG))
        for side in (-1.,1.):
            v=side*(d*.5-.053)
            surf.extend([box([u,y*.5,v],[.047,y,.046],LEG),box([u,.029,v],[.05,.058,.049],BROWN)])
    surf.append(box([0.,y-.052,d*.5-.053],[w-.069,.067,.026],LEG))
    if h>.574:surf.append(box([0.,y*.21,d*.5-.054],[w-.067,.036,.033],LEG))
    return place_parts(center,ry(az),surf)
def object_motion(name,t,center,orientation,blocks,show=None,gone=None):
    body=np.column_stack([center,tr(np.broadcast_to(orientation,(len(t),3,3))).reshape(-1,9)])
    obj=dict(name=name,blocks=blocks,frames=body.round(6).tolist(),fps=round(float(1./(t[1]-t[0])),6))
    if show is not None:obj['in']=float(show)
    if gone is not None:obj['out']=float(gone)
    return obj
def object_tracks(scene,hz,n):
    """XYZ, xyzw, XYZ scale. Visible objects have unit scale. Hide with
    zero scale outside the same temporal bounds used during drawing."""
    import scenery65
    scenery65.capture(scene)
    from kin12 import qtime,quat
    tracks={}
    t=np.arange(n)/hz
    for obj in (scene or {}).get('objects',[]):
        name=obj['name']
        assert name not in tracks and name!='body'
        arr=np.asarray(obj['frames'],dtype=float)
        assert arr.shape==(n,12) and abs(hz-obj['fps'])<1.e-4
        q=qtime(quat(tr(arr[:,3:].reshape(n,3,3))))
        use=(t>=obj.get('in',-1.))&(t<obj.get('out',t[-1]+1.))
        tracks[name]=np.column_stack([arr[:,:3],q,np.repeat(use[:,None],3,1)]).astype('<f4')
    return tracks
