"""Self-contained 13.8 single-actor recipes on the shared public rig."""
import numpy as np
from am import (V, EX, EY, EZ, RAD, PI, Rigid, generate, mv, mix, ry, degrees,
                clock, remap, smoother, stand_object)
from control import Actor, phase, guide
from dynamics import hinge
from coordination import Contact, assist
from assembly import (Stage, PAIR, rod, bead, box, block, cylinder, PINE, JADE,
                      BARK, GOLD, OAK, SAND, BLUE, CLAY, MILK, MOSS)
from furniture import table, tiled


def when(x,y,t):
    a=np.abs(x-y)
    return float(t[a.argmin()])


def mask(t,a,b=None,pre=.41,post=.42):
    return phase(t,a,b,rise=pre,fall=post)


def close(t,a,b=None):
    return mask(t,a,b,.19,.239)


def planted(seconds=5,*,pos=(0,0,0),heading=0.,seed=11,**kw):
    return Actor.make('stand',seconds=seconds,at=pos,facing=heading,seed=seed,**(dict(stagger=.108,stance=.252,arm=.89)|kw))


def pull_chair():
    src,info=generate('seat',True,start='walk',end='sit',hands='loose',height=.458,entry=90,wait=1.65,
        speed=.904,seed=338,scale=1.04,pace=1.11)
    cx=float(info.scene['blocks'][2]['c'][0]);cz=float(info.scene['blocks'][2]['c'][2])
    original=np.arange(len(src))/60
    approach=when(src[:,0],cx-.524,original)
    leave=when(src[:,0],cx-.322,original)
    moment=leave+.557
    tags=dict(info.events)
    t=clock(original[-1]+.58)
    keys=[(0.,0.),(approach-.41,approach-.41),(approach+.074,approach),
          (moment,leave),(moment+.614,leave+.034+.614),(t[-1],original[-1])]
    x=remap(t,src,keys)
    a=Actor(x)
    start=approach+.129;end=moment+.042
    slide0=smoother(t,start,end);down=phase(t,start-.018,end-.067,rise=.66,fall=.52)
    a.support(down=.144*down,back=.0,side=.027*down,pitch=9.82*down,twist=21.2*down,spread=2.9*down)
    a.torso(20.*down,19.*down,-5.4*down)
    chair_center=V(cx,0.,cz+.334*(1.-slide0))
    body=Rigid(chair_center,ry(2.92*RAD*np.sin(slide0*PI)))
    grip=[-.242,.732,.123]
    on=phase(t,start-.047,end,rise=.419,fall=.389)
    a.look_at(body.point(grip),phase(t,start-.211,end-.062,rise=.49,fall=.473)*.88,vertical=46.)
    a.hold(1,body,local=grip,axis=EZ,inward=-EY,pole=[-.46,-.59,-.56],on=on,
           close=close(t,start,end-.04),name='椅子侧扶手',axis_mode='power')
    pieces=[]
    for item in info.scene['blocks'][2:]:
        p=item.copy();p['c']=(np.asarray(item['c'])-[cx,0.,cz]).tolist()
        pieces.append(p)
    for s in PAIR:
        pieces.extend([rod([s*.242,.731,-.188],[s*.242,.731,.158],.016,PINE),
            rod([s*.242,.445,.139],[s*.242,.729,.139],.013,BARK),bead([s*.242,.732,.16],.018,GOLD)])
    sc=Stage('抽椅入座',a,scene=tiled('书房',-1.93,1.91,width=6.1))
    sc.add('扶手椅',body,pieces)
    sc.put(table(1.078,.552,.789),[cx,0,.625])
    sc.put(stand_object('cup',.037,.112),[cx+.255,.856,.493])
    sc.put([block([.0,.806,.613],[.182,.034,.221],JADE,degrees(y=-8))],[cx,0.,0.])
    sc.labels(('握住扶手',start),('拉开',end),('转身',tags['脚步朝前']+.58),('坐下',tags['落座']+.58))
    return sc


def cupboard():
    a=planted(6.87,stance=.24,stagger=.149,seed=43)
    t=a.t
    hinge_x=.409;front=.457;width=.4754;bottom=.834;top=1.426
    open_a=1.017;open_b=2.16;close_a=4.704;close_b=5.89
    pull=phase(t,open_b,close_a,rise=open_b-open_a,fall=close_b-close_a)
    half=(bottom+top)/2
    door=hinge(t,[hinge_x,half,front],[-width*.5,0.,0.],EY,-61.25*pull)
    parts=[box([0.,0.,0.],[width,top-bottom,.024],PINE),box([0.,0.,-.012],[width-.069,top-bottom-.087,.013],JADE)]
    g=[-width*.5+.0665,-.023,-.066]
    for sign in PAIR:parts.append(rod([g[0],g[1]+sign*.056,-.01],[g[0],g[1]+sign*.056,g[2]],.009,GOLD))
    parts.append(rod([g[0],g[1]-.066,g[2]],[g[0],g[1]+.066,g[2]],.012,GOLD))
    holding=phase(t,open_a-.047,close_b+.031,rise=.567,fall=.56)
    slide=phase(t,2.94,3.54,rise=.673,fall=.842)
    bias=phase(t,open_a-.12,close_b+.013,rise=.659,fall=.68)
    take=2.987;settle=4.15
    a.support(down=.031*bias+.083*slide,back=-.043*slide-.011*bias+.0295*pull,side=.0414*pull-.033*slide,
              pitch=4.*bias+7.*slide,twist=-8.*bias+18.*slide)
    a.torso(6.36*bias+22.41*slide,-9.*bias+22.3*slide,-5.8*pull)
    h=.188;rad=.035;on=mask(t,take,None,.708)
    obj=guide(t,(take,[.067,bottom+.092,front+.111]),(take+.22,[.069,bottom+.169,front+.099]),
        (3.733,[-.066,1.01,.372]),(settle,[-.145,1.055,.288]),(5.41,[-.166,.994,.224]),
        (6.35,[-.093,1.134,.308]),through=.24)
    bottle=Rigid(obj,degrees(x=-3.*slide+2.*smoother(t,4.36,5.624),z=-3.5*slide))
    assist(a,[(Contact(a,1,g,holding),door),(Contact(a,-1,(0,0,0),on),bottle)],max_tilt=7.)
    # The hand stays on the outer face of the pull as it swings around.
    lead=mask(t,open_b-.061,close_a+.04,.916,.968)
    handle_pole=V(.562*(1.-lead)-.223*lead,-.774+1.06*lead,-.82-.206*lead)
    forward=mv(ry(pull*11.5*RAD),-EX)
    a.hold(1,door.point(g),pole=handle_pole,on=holding,close=close(t,open_a,close_b),axis=EY,inward=forward,axis_mode='power',name='门把')
    a.hold(-1,bottle,on=on,close=close(t,take),kind='vessel',axis=EY,inward=EX,radius=rad,name='取瓶',axis_mode='power')
    eye_target=mix(door.point(g),obj,mask(t,2.345,4.24,.527,.405)[:,None])
    eye_target=mix(eye_target,obj,smoother(t,5.721,6.28)[:,None])
    a.look_at(eye_target,mask(t,.52,None,.482)*.795,lead=.166,vertical=38.)
    scene=Stage('开柜取瓶',a,scene=tiled('橱柜',-1.56,2.31,width=4.32))
    scene.add('橱门',door,parts).add('饮水瓶',bottle,stand_object('bottle',rad,h,BLUE))
    x=hinge_x-width*.5
    scene.put([box([x,bottom*.5,front+.154],[width+.052,bottom,.294],OAK),
               box([x,half,front+.297],[width+.061,top-bottom+.052,.022],SAND)])
    for s in PAIR:
        scene.put([box([x+s*(width/2+.01),half,front+.164],[.022,top-bottom,.279],BARK),
                   box([x,half+s*(.5*(top-bottom)+.013),front+.142],[width+.077,.026,.345],OAK)])
    for j in (0,1):
        scene.put([block([x+.128+j*.069,1.024,front+.196],[.058,.351,.154],CLAY if j else JADE)])
    scene.labels(('开门',open_a),('握瓶',take),('取出',settle),('关门',close_a),('松手',close_b+.028))
    return scene


def drink():
    a=planted(7.618,stagger=.114,stance=.229,seed=917)
    t=a.t
    contact,tip,back,release=1.173,2.823,4.322,6.154
    take=mask(t,contact-.092,contact+.14,.673,.662)
    put=mask(t,release-.166,release+.066,.739,.73)
    bias=take+put
    reach=mask(t,contact-.03,release+.053,.675,.561)
    lift=mask(t,tip+.269,back-.112,1.127,1.181)
    tilt=mask(t,tip+.674,back-.154,.804,.796)
    a.support(down=.111*bias+.004*lift,side=.025*bias-.019*lift,
               pitch=9.7*bias,twist=-2.79*bias,spread=2.3*bias)
    a.torso(bend=17.14*bias-3.5*tilt,twist=-5.43*bias+4.49*lift,
        roll=-2.86*bias+1.7*lift,head_retain=.64)
    h=.109;r=.0349;table_y=.782
    first=np.array([.237,table_y+.579*h,.333])
    second=np.array([.165,first[1],.362])
    free=guide(t,(contact,first),(1.474,[.223,.985,.338]),(1.941,[.16,1.17,.289]),(2.454,[.069,1.316,.223]),
          (tip,[.016,1.36,.161]),(back,[.012,1.37,.174]),(4.913,[.073,1.243,.276]),
          (5.472,[.158,1.057,.326]),(5.928,[.164,.923,.367]),(release,second),through=.49)
    tracking=mask(t,.6,1.359,.499,.797)+mask(t,5.482,6.39,.629,.623)
    a.look_at(free,tracking*.846,lead=.127,vertical=42.)
    # The neck and head lift slightly as the near rim touches the lower lip.
    nod=guide(t,(1.745,0.),(2.54,9.4),(2.931,7.21),(3.683,-6.73),(3.911,-5.87),
          (4.072,-7.8),(4.576,3.1),(5.393,.0),through=.18)
    for j,fraction in ((4,.42),(5,1.)):
        a.r[j]=a.r[j]@degrees(x=nod*fraction,y=2.39*fraction*lift)
    lip=a.at(5)+mv(a.r[5],[.0,-.018,.0858])
    wrist=guide(t,(.0,0.),(1.693,-1.74),(2.512,-8.81),(tip,-14.85),(3.66,-39.81),
        (3.822,-40.09),(4.059,-43.73),(back,-28.21),(4.884,-9.31),(5.802,0.),through=.236)
    rotation=degrees(x=wrist,z=-1.36*lift)
    near=V(0.,.421*h,-r)
    lock=mask(t,tip-.014,back+.063,.624,.704)
    cup=Rigid(mix(free,lip-mv(rotation,near),lock[:,None]),rotation)
    a.hold(1,cup,on=reach,axis=EY,inward=-EX,close=mask(t,contact-.044,release+.018,.273,.254),
       pole=[.643,-.946,-.495],radius=r,kind='vessel',axis_mode='power',name='茶杯')
    sc=Stage('拿杯喝水',a,scene=tiled('茶台',-1.61,2.388,3.76))
    sc.put(table(1.073,.467,table_y),[.17,0.,.475])
    sc.put([box([.2,table_y+.001,.364],[.261,.002,.135],MOSS),cylinder([-.164,table_y+.003,.484],.064,.006,OAK)])
    sc.add('白瓷杯',cup,stand_object('cup',r,h,MILK))
    sc.labels(('握杯',contact),('抬杯',1.89),('杯沿到唇',tip),('仰头',3.759),('放低杯子',4.58),('杯子落桌',release),('松手',6.424))
    return sc


def make_life(task,options):
    if options:
        raise ValueError('Archived recipes take no overrides')
    routines={'pull_chair':pull_chair,
              'cupboard':cupboard,
              'drink':drink}
    return routines[task]()
