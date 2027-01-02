"""Two fixed 13.6 single-actor C takes remapped to the portable body.
The original inputs and task-dependent timing are preserved. Both grips
use the old directed shaft and classic reach conventions.
"""
import numpy as np
from am import (PI,RAD,EY,EZ,EX,Body,Rigid,V,flat_room,box,cylinder,
                round_shape,align,length,unit,mv,xyz,degrees,generate,smooth,
                alpha,curve,mix,smoother,vec)
from assembly import Stage

S=(-1,1)
ink=[.115,.237,.261]
jade=[.087,.534,.516]
aqua=[.266,.712,.643]
brass=[.951,.655,.191]
wood=[.704,.404,.211]
cream=[.988,.881,.682]
red=[.913,.311,.159]
chalk=[.953,.943,.871]

def bar(p,q,r,c,n=12):
    p,q=np.asarray(p),np.asarray(q)
    v=q-p
    return cylinder((p+q)*.5,r,length(v),c,align(EY,v),n)

def rotbox(c,size,rgb,r):
    return box(c,size,rgb,rot=np.asarray(r).reshape(-1).round(7).tolist())

def scene(name,actor,margin=1.4,width=4.):
    path=actor.root[:,2]
    d=flat_room(name,min(path)-margin,max(path)+margin,width)
    d['objects']=[]
    return d

def gate(z,span=.531):
    parts=[box([0,1.972,z],[2*span+.141,.094,.116],ink),
           box([0,1.933,z],[2*span,.024,.117],brass)]
    for s in S:
        parts.extend([box([s*(span+.035),.968,z],[.07,1.933,.097],ink),
                 box([s*(span+.004),.968,z],[.016,1.933,.115],wood),
                 box([s*(span+.035),.089,z],[.099,.178,.142],brass)])
    return parts

def cart_parts():
    body=[box([0,-.151,.584],[.499,.033,.591],ink),
          rotbox([0,-.022,.934],[.587,.301,.027],jade,degrees(22)),
          rotbox([0,-.023,.231],[.582,.301,.027],jade,degrees(-22))]
    for s in S:
        body.extend([rotbox([s*.276,-.022,.582],[.024,.288,.736],jade,degrees(0,0,-s*12)),
                 box([s*.305,.116,.584],[.032,.031,.809],aqua),
                 bar([s*.228,-.065,-.076],[s*.19,-.208,.765],.021,wood),
                 bar([s*.228,-.065,-.076],[s*.176,.065,.076],.019,ink),
                 bar([s*.176,.065,.076],[s*.218,-.105,.169],.014,wood),
                 bar([s*.19,-.208,.765],[s*.061,-.662,.925],.026,ink),
                 bar([s*.061,-.662,.925],[s*.184,-.17,.418],.018,ink),
                 bar([s*.171,-.161,.473],[s*.177,-.473,.395],.016,wood),
                 bar([s*.172,-.186,.623],[s*.177,-.473,.395],.013,ink)])
    for j in range(3):
        for k in range(2):
            body.append(round_shape([k*.215-.105,-.003,.388+j*.183],.105,.95,brass if (k+j)%2 else red))
    body.append(bar([-.17,-.48,.395],[.17,-.48,.395],.015,ink))
    body.append(bar([-.102,-.662,.925],[.102,-.662,.925],.024,brass))
    wheel=[cylinder([0,0,0],.172,.077,ink,degrees(0,0,90)),cylinder([0,0,0],.126,.082,cream,degrees(0,0,90)),
           cylinder([0,0,0],.043,.088,brass,degrees(0,0,90))]
    for s in S:
        for k in range(6):
            ray=mv(xyz(k*PI/3),EY)
            wheel.append(bar([.041*s,0,0],.041*s*EX+.122*ray,.007,wood))
    return body,wheel

def act04():
    x=generate('course',levels=((.94,.93),(0,1.09),(.98,1.73)))
    a=Body(x)
    t=a.t
    rise=alpha(t,2.07,2.69,3.09,3.62)
    a.shift(right=-.062*rise,down=.016*rise+.023*alpha(t,1.85,2.3,2.32,2.67),forward=.032*rise,heading=0)
    a.torso(-7.2*rise+1.9,-6*rise,4.3*rise)
    # 膝先带起小腿，推门后足尖下垂、再向支撑脚旁回收。
    swing=alpha(t,2.15,2.94,2.99,3.58)
    ankle=alpha(t,2.1,2.71,3.09,3.58)
    angles=[(-77*swing,0,-6*swing),(47*ankle,0,1.7*ankle),(32*ankle,0,0),(25*ankle,0,0)]
    for j,args in zip([83,84,85,86],angles):a.r[j]=degrees(*args)@a.r[j]
    knee=a.at(84)
    tap=round(2.5*60)
    hinge=V(-.492,0,knee[tap,2]+.076)
    a.look(mix(hinge+V(.579,.725,0),a.root+V(0,.392,2.3),smoother(t,3.09,3.65)[:,None]),alpha(t,.51,1.42,3.45,4.16)*.79)
    front=V(0,.205+.084*rise,.229-.046*rise)
    c=smooth(a.root,1.93)+front
    item=Rigid(c,degrees(1.17*np.cos(t*4.56)-5*rise,-.85*np.sin(t*3.79),1.11*np.sin(t*4.01)+2*rise))
    for s in S:
        item.attach(a,s,[s*.174,0,0],1,.89,'flat',solver='classic',axis=EZ,inward=-s*EX)
    parts=[box([0,0,0],[.35,.239,.223],wood),box([0,.122,0],[.356,.025,.226],cream),
           box([0,.006,0],[.043,.261,.228],brass),box([0,.021,.116],[.116,.069,.003],chalk)]
    for k in range(3):parts.append(box([0,.038-.016*k,.118],[.08-.011*k,.006,.003],ink))
    # 门绕固定门轴转动，接触期间跟随膝盖，脱离后惯性开至限位。
    rel=knee-hinge
    push=np.arctan2(rel[:,2]+.076,rel[:,0])/RAD
    end=tap+7
    rot=curve(t,(t[tap],0.),(t[tap+4],push[tap+4]),(t[end],push[end]),(2.83,29.),(3.36,77.),(3.82,96.),(4.41,92.),(6.24,92.))
    door=Rigid(vec(hinge,a.n),degrees(0,-rot))
    leaf=[box([.489,.468,0],[.957,.903,.038],jade),
          box([.489,.665,-.024],[.885,.321,.011],aqua),
          box([.489,.854,0],[.959,.048,.055],brass),
          box([.489,1.849,0],[.959,.094,.055],jade)]
    for x0 in (.055,.919):
        leaf.append(box([x0,1.332,0],[.093,1,.05],jade))
    for y in (.132,1.721):leaf.append(cylinder([.014,y,0],.027,.164,brass))
    leaf.extend([box([.91,1.084,-.052],[.046,.162,.063],ink),box([.862,1.113,-.095],[.149,.03,.031],brass)])
    sc=scene('双手占用',a)
    sc['blocks']+=gate(hinge[2],.493)
    sc['objects']=[item.prop('parcel',parts),door.prop('door',leaf)]
    return _stage(a,sc,[['收步',1.93],['抬箱提膝',2.26],['对齐',t[tap]],['门扇敞开',3.82],['穿门',t[np.argmin(abs(a.root[:,2]-hinge[2]))]]],'双手抱箱在门前收步，重心移向左脚，把箱子稍稍举高，右膝向前顶开门后落脚进门。')

def act07():
    heights=((0,0),(1.26,0),(1.94,.085),(2.43,.013),(2.82,.056),(3.45,.231),(4.19,.02),(4.73,.068),(5.3,0),(7.5,0))
    x,cfg=generate('hill',True,distance=5.87,speed=.92,profile=heights,caution=.88,footing=1,rough=.009,seed=73,arms_in=.81)
    a=Body(x)
    t=a.t
    z=a.root[:,2]
    effort=alpha(z,1.22,2.06,2.42,2.98)
    brace=alpha(z,2.29,2.92,3.27,3.87)
    a.torso(6.9+6*effort-3.9*brace,2.7*np.sin(3.7*t))
    a.look(a.root+V(.08,-.67-.24*effort,1.62),.64)
    handles=smooth(a.root,2.4)+V(-.006*np.sin(2.4*t),.004+.033*effort+.019*brace,.265+.031*effort)
    field=cfg.surface
    test=np.linspace(-.171,.171,67)
    pitch=a.z
    for _ in range(6):
        axle0=handles+mv(xyz(pitch),V(0,-.662,.925))
        ymax=np.max(field(axle0[:,0,None],axle0[:,2,None]+test)+np.sqrt(.172**2-test**2),axis=1)
        pitch-=np.arcsin(np.clip((ymax-axle0[:,1])/.94,-.42,.42))
    start=Rigid(handles,xyz(pitch))
    for s in S:
        start.attach(a,s,[s*.202,0,0],1,1,'shaft',solver='classic',axis_mode='directed',axis=V(-s*.342,.855,1),inward=-s*EX,pole=V(.47*s,-.77,-1))
    axle=start.point([0,-.662,.925])
    dist=np.r_[0,np.cumsum(length(np.diff(axle,axis=0)))]
    wheel=Rigid(axle,xyz(dist/.172))
    bodyparts,wheelparts=cart_parts()
    from surface12 import mesh_grid
    sc=mesh_grid(field,(-1.38,1.38,-1.1,8.14),spacing=.058,title='起伏路面')
    sc['blocks']=[]
    sc['objects']=[start.prop('barrow',bodyparts),wheel.prop('wheel',wheelparts)]
    return _stage(a,sc,[['第一次起伏',t[np.argmin(abs(axle[:,2]-1.94))]],['对齐',t[np.argmin(abs(axle[:,2]-3.45))]],['推车人登顶',t[np.argmin(abs(z-3.45))]]],'双手抬把推独轮车，车轮沿坡面滚动。遇到高坎时前倾上推，下坡时屈臂稳住车斗。')

def _stage(actor,scene,events,note):
    stage=Stage(scene['name'],actor,scene=scene).labels(*events)
    stage.meta['note']=note
    return stage


WORK={'Mix136Q04MainC':act04,'Mix136Q07MainC':act07}


def make_work(task,options):
    if task not in WORK:
        raise ValueError('Unknown work scene')
    if options:
        raise ValueError('This is a fixed take')
    return WORK[task]()
