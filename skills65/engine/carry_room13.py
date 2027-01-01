"""AC02 parcel room. The stations obey the delivery solver; geometry shares the grip frame."""
from objects12 import *
from kin12 import ease,smoother
from math import sin,cos
def fruit_caddy(q):
    # Shallow split timber basket, reinforced side grip on each palm.
    width=q.width;depth=q.depth;height=q.size;rim=height*(1.-q.grip)
    base=-height*q.grip
    oak=[.729,.443,.196];tea=[.524,.301,.148];light=[.912,.676,.37]
    oil=[.138,.39,.386];honey=[.801,.502,.254]
    slats=[.937,.741,.462]
    out=[box([0.,base+.006,0.],[width-.019,.012,depth-.012],tea)]
    for sign in [-1.,1.]:
        # Thin horizontal laths taper slightly toward the base.
        for i in range(7):
            frac=(i+.5)/7.;fit=.916+.079*frac
            hue=(honey,slats,light,slats,honey,slats,light)[i]
            out.append(box([0.,base+height*frac,sign*(depth*fit*.5-.0054)],
                [fit*width-.012,height*.124,.011],hue))
            out.append(box([sign*(width*.5-.008),base+height*frac,0.],
                [.012,height*.129,depth*fit-.015],hue))
        for at in (-.335,.0,.335):
            out.append(box([at*width,base+.5*height,sign*(depth*.49-.001)],
                [.015,.976*height,.0096],oak if at else light))
        for y,hue,width0 in ((base+.012,tea,.022),(rim-.014,oil,.024),(rim-.0021,light,.007)):
            out.append(box([.0,y,sign*(depth*.5-.003)],[width,width0,.014],hue))
            out.append(box([sign*(width*.5-.005),y,.0],[.013,width0,depth-.015],hue))
        out.append(box([sign*(width*.5-.004),.0,.0],[.014,.098,.731*depth],oak))
        out.append(box([sign*(width*.5+.001),.024,.0],[.006,.009,.566*depth],tea))
    # The fruit are integral to the rigid tray. The stem and leaf are small
    # enough for a close camera and remain distinct at workbench scale.
    tones=[[.78,.148,.064],[.956,.536,.086],[.88,.29,.082],[.55,.708,.196],[.862,.136,.055]]
    countX=max(2,min(4,int((width-.027)/.09)))
    countZ=max(2,min(3,int((depth-.019)/.079)))
    radius=.486*min((width-.034)/countX,(depth-.04)/countZ)
    for i in range(countX):
        for j in range(countZ):
            phase=i*1.47+j*2.69
            p=np.array([(width-.037)*((.5+i)/countX-.5),rim-.37*radius+.12*radius*sin(phase),
                        (depth-.041)*((.5+j)/countZ-.5)])
            r=radius*(.92+.049*cos(phase))
            red=(2*i+j*3)%len(tones)
            prof=[[-r,.0],[-.76*r,.698*r],[-.26*r,.958*r],[.231*r,r],[.563*r,.947*r],
                  [.808*r,.674*r],[.831*r,.373*r],[.69*r,.0]]
            out.append(turn_part(p,prof,tones[red],detail=18))
            if red!=1:
                out.append(cylinder(p+[0,.91*r,0],.061*r,.449*r,tea,n=8))
                out.append(round_shape(p+[.21*r*cos(phase),r,.205*r*sin(phase)],.266*r,.36,[.228,.5,.235]))
    return out
def service_cabinet(center,h,az=0.,w=.838,d=.444):
    wood=[.816,.603,.379];black=[.084,.225,.222]
    green=[.17,.395,.353];front=[.244,.49,.442]
    out=[box([0,h-.016,0],[w,.032,d],wood),box([0,h-.036,0],[w-.012,.01,d-.01],GOLD),
         box([0,(h+.035)*.5,0],[w-.037,h-.119,d-.027],black)]
    y0=.098;parts=3 if h>.715 else 2
    dy=(h-y0-.062)/parts
    for j in range(parts):
        y=y0+(j+.5)*dy
        out.append(box([0,y,-.5*d+.014],[w-.064,dy-.012,.021],green))
        out.append(box([0,y,-.5*d+.002],[w-.092,dy-.039,.005],front))
        for s in (-1.,1.):
            out.append(box([s*.068,y,-.5*d-.008],[.013,.022,.022],GOLD))
        out.append(box([0,y,-.5*d-.019],[.163,.013,.014],GOLD))
    for s in (-1.,1.):
        for z in (-1.,1.):out.append(box([s*(w*.5-.064),.043,z*(d*.5-.05)],[.055,.086,.055],green))
    return place_parts(center,ry(az),out)
def set_rails(a,service='simple'):
    p=a.p
    lo,hi=a.root[:,2].min(),a.root[:,2].max()
    span=max(6.,float(np.max(abs(a.root[:,0]))*2.+4.))
    out=flat_room('送达',lo=lo-3.,hi=hi+3.,width=span)['blocks']
    for b in a.stations:
        h=b.height-a.offset
        if h<=.008:continue
        shared=a.pick and a.put and not(p.turn or p.travel)
        if b.put and shared:continue
        amount=p.put_inset if b.put else p.take_inset
        extra=max(p.take_inset,p.put_inset) if shared else amount
        mid=.091+.066*ease(h,.716,1.036)+.5*extra-amount
        pos=b.anchor*np.array([1.,0.,1.])+mv(b.ori,EZ)*mid
        gap=.034 if p.kind=='tray'else .0
        w=max(.631,p.width+.172)+gap
        d=max(p.depth+.183,.439)+extra
        if b.put and h>.363 and service=='cabinet':
            out.extend(service_cabinet(pos,h,b.face,max(.826,w+.109),d))
        else:
            width=1.20 if b.put and service=='bench'else w
            out.extend(stand_table(pos,h,b.face,width,d))
    a.scene['blocks']=out
def wooden_corner(a,margin=.113,width=.829,depth=.61,height=.73):
    # The optional comparison table is aligned to the turning route, not a
    # navigation input. Fit its nearest corner just inside the bend.
    q=a.p
    if abs(q.turn)<41. or not q.travel:return
    at=int(np.argmin(abs(a.t-a.mid)));s=np.sign(q.turn)
    turn=a.depart+.5*q.turn*np.pi/180.
    local=ry(turn-s*np.pi*.25)
    origin=a.root[at]*np.array([1.,0.,1.])
    outward=local@np.array([s,0.,-1.])/np.sqrt(2.)
    # Cold geometry can sit at floor level even when the carried item passes above it.
    points=mv(local.T,a.root-origin)
    p=mv(local.T,a.itemCenter-origin)
    half=np.array([width/2,depth/2])
    def distance(x,d):
        center=np.array([s,-1.])*(d/np.sqrt(2.)+half)
        dd=np.abs(x[:,[0,2]]-center)-half
        return np.min(np.linalg.norm(np.maximum(dd,0.),axis=1))
    def gap(d):return min(distance(points,d)-.246,distance(p,d)-.53*max(q.width,q.depth))
    left=.23;right=1.55
    for i in range(16):
        location=(left+right)*.5
        if gap(location)<margin:left=location
        else:right=location
    pos=origin+right*outward+mv(local,np.array([s*width/2,0.,-depth/2]))
    az=turn-s*np.pi*.25
    a.scene['blocks']+=stand_table(pos,height,az,width,depth)
    a.desk=dict(center=pos.tolist(),angle=az,width=width,depth=depth,height=height,
                  gap=float(gap(right)),corner=(origin+right*outward).tolist())
def furnish(a,vessel,room,turntable=False):
    if vessel not in ('parcel','fruit','tea'):raise ValueError('unknown load')
    if room not in ('simple','cabinet','bench'):raise ValueError('unknown station')
    if (vessel=='tea')!=(a.p.kind=='tray'):raise ValueError('tea requires a two-handle tray')
    if vessel=='fruit':
        ob=a.scene['objects'][0]
        ob['blocks']=fruit_caddy(a.p);ob['name']='果筐'
    if room!='simple':set_rails(a,room)
    if turntable:wooden_corner(a)
