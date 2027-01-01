"""I9 | A level carrier with two angled grips.
The angle of a hand is chosen around its handle. The shoulder, arm,
wrist and fingers settle onto that grasp during the reach.
"""
from freight13 import *
from work_grip12 import grasp_arm,simple_request
from objects12 import stand_object,object_offset,cylinder,turn_part,DEEP,GOLD,GLAZE,WOOD,GREEN
RAIL=.452
def axis(s):
    return V(-s*np.sin(RAIL),np.cos(RAIL),.0)
def interior(s):
    return V(-s*np.cos(RAIL),-np.sin(RAIL),.0)
def service_set(p):
    w=p.width*.5;d=p.depth;hh=p.grip*p.size;y=-hh
    fold=(hh-.015)*np.tan(RAIL)
    deep=[.108,.309,.292];glow=[.845,.514,.198]
    c=[.691,.391,.236];top=[.916,.736,.558]
    arr=[box([0.,y+.008,0.],[2*w+2*fold+.043,.016,d],c),
         box([0.,y+.018,.0],[2*w-.074,.004,d-.031],top)]
    for s in (-1,1):
        arr.append(box([.0,y+.025,s*(d/2-.009)],[2*w+2*fold+.043,.031,.018],deep))
        arr.append(box([.0,y+.039,s*(d/2-.009)],[2*w+2*fold+.044,.004,.0183],glow))
        x0=w+fold
        arr.append(box([s*x0,y+.023,.0],[.033,.031,d-.016],deep))
        low=-(hh-.025)/np.cos(RAIL);high=.0687
        rot=xyz(.0,.0,s*RAIL)
        o=s*w*EX;b=axis(s)
        arr+=[cylinder(o+b*((low+high)*.5),.0128,high-low,WOOD,rot,20)]
        for z in (low+.008,high-.006):
            arr+=[cylinder(o+b*z,.015,.018,glow,rot,20)]
    d0=p.depth
    for side in (-1,1):
        h=.099+.009*(side>0);r=.034
        pieces=stand_object('cup',r,h,[.132,.481,.467]if side>0 else [.892,.798,.625])
        offset=V(side*w*.426,y+.021+.579*h,-side*d0*.132)
        for b in pieces:
            b['c']=(np.array(b['c'])+offset).tolist()
            arr.append(b)
        # Dark tea under a pale rolled edge.
        arr+=[cylinder(offset+V(.0,.421*h-.012,.0),.874*r,.002,[.444,.214,.082])]
    return arr
def level_center(a):
    t=a.t;h=a.hz;p=a.p
    held=np.ones_like(t)
    for b in a.stations:
        held*=smoother(b.u,.109,.694)
    if a.give:held*=1.-smoother((t-a.u)*a.fast,-.815,-.031)
    long=a.itemCenter-a.root
    # The hands follow the torso, while the tray is protected from the
    # shoulder swing and most of the vertical impact at heel strike.
    level=mv(ry(-a.yawBox),long)
    center=a.root+mv(ry(a.yawBox),V(.74*level[:,0],.1-.013*p.load+.005*a.bob,
        .237+.394*(p.depth-.236)-.011*p.load+.005*np.sin(t*3.012)))
    center[:,1]=smooth(center[:,1],.107*h)
    a.itemCenter=combine(a.itemCenter,center,held)
    neutral=ry(a.yawBox)
    rot0=a.itemRotation
    a.itemRotation=blend(neutral,rot0,.226+.125*(1.-held))
    a.trayActive=held
def grips(a,solve=True,aim=None):
    p=a.p;tz=a.t;h=a.hz;K=a.itemRotation
    result={}
    for s in (-1,1):
        lead=a.left*s
        pick=(tz-a.c)*a.fast+.013*lead
        put=(tz-a.u)*a.fast-.014*lead
        on=smoother(pick,-.716,-.143)*(1.-smoother(put,.165,.701))
        clamp=smoother(pick,-.184,.011)*(1.-smoother(put,.003,.215))
        closeness=smoother(pick,-.236,-.042)*(1.-smoother(put,.038,.248))
        live=a.itemCenter.copy()
        for b in a.stations:
            u=b.u+.014*lead
            w=1.-smoother(u,-.294,-.01)
            ref=b.anchor+mv(b.ori,V(a.zero,b.f.hand-b.f.touch.hand,
                                 b.f.distance-b.f.touch.distance))
            live=combine(live,ref,w)
        if a.give:
            slot=np.argmin(abs(put));point=live[slot]
            pull=mv(ry(a.h),V(a.zero,.109*smoother(put,.095,.492),.243*smoother(put,.0,.48)))
            live=combine(live,np.broadcast_to(point,live.shape),smoother(put,-.033,.074))
            live-=pull
        margin=(1.-closeness)
        height=-.019*margin
        loc=V(s*(.5*p.width+.078*margin),height,-.033*margin)
        center=live+mv(K,loc)
        ys=a.h+.446*wrap(a.yawBox-a.h)
        guide=mv(ry(ys),V(s*(.245+.134*p.load+.134*margin),a.zero-1.,a.zero-.317))
        if aim is not None:guide=aim(a,s,center,guide)
        request=simple_request(center,mv(K,axis(s)),mv(K,interior(s)),guide,grip=clamp,
               hold=on,smooth=.023,bend=.249)
        result[s]=grasp_arm(a,s,request,solve)
    a.hands=result
    return result
def arrange(a,clearance=None,aim=None):
    level_center(a)
    if clearance is not None:clearance(a)
    confer(a)
    gaze(a)
    grips(a,aim=aim)
    stage(a)
    p=a.p
    a.scene['objects']=[object_motion('双耳茶盘',a.t,a.itemCenter,a.itemRotation,
                            service_set(p),gone=a.u+.236 if a.give else None)]
