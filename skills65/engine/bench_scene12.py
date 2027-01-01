"""Practice objects for repeated bimanual work. The grip axes and the
roller move independently. All stationary surfaces share the task frame."""
from objects12 import *
from kin12 import V,xyz,unit,dot,cross,length
from implement_scene12 import STEEL,COTTON,THREAD,LINE,FLAX,ORANGE
HORIZ=np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]])
def tube(a,b,r,tone):
    a=np.asarray(a);b=np.asarray(b);up=unit(b-a)
    chosen=EZ if abs(dot(up,EZ))<.84 else EX
    axis=unit(cross(up,chosen))
    return cylinder((.5*(a+b)).tolist(),r,float(length(b-a)),tone,np.stack((axis,up,cross(axis,up)),axis=-1),n=16)
def pump_scene(a):
    t=a.t;room=flat_room('脚踩底座打气')
    p=a.p;h=a.surface-.098;c=a.counter;plate=a.plateAt;w=.5*a.width
    base=room['blocks']
    base.append(box([plate[0],.014,plate[2]+.062],[.155,.028,.319],DEEP))
    base.append(box([c[0],.023,c[2]],[.213,.046,.103],DEEP))
    for side in (-1.,1.):
        base.append(tube((c[0]+.042*side,.022,c[2]),(plate[0]+.054*side,.014,plate[2]+.09),.014,STEEL))
    base.extend(place_parts(c,ID,[cylinder([0,h*.5,0],.028,h,GREEN),
        cylinder([0,.061,0],.035,.039,STEEL),cylinder([0,.092,0],.029,.019,GOLD),
        cylinder([0,h-.012,0],.032,.038,DEEP),cylinder([0,h-.045,0],.029,.013,GOLD),
        cylinder([0,h+.006,0],.025,.011,STEEL)]))
    start=c+V(.024,.054,0.)
    q=np.linspace(0,1,13)
    path=start+V(.288*q,.042*np.sin(q*3.5)-.051*q,.391*q*q-.013*np.sin(5*q))
    base.extend(tube(a0,b0,.007,STEEL)for a0,b0 in zip(path[:-1],path[1:]))
    base.append(tube(path[-2],path[-1],.012,ORANGE))
    # Bound the inner rod by the top and bottom of this specific stroke.
    rise=float(a.center[:,1].max()-h)+.012
    rod=min(rise,float(a.center[:,1].min())-.011)
    shaft=[cylinder([0,-.5*rod,0],.0105,rod,[.624,.695,.693]),
       cylinder([0,0,0],.011,2*(w+.05),STEEL,HORIZ),
       cylinder([0,-.018,0],.019,.057,GREEN),cylinder([0,-.054,0],.013,.016,GOLD)]
    for s in (-1.,1.):
        shaft.extend([cylinder([s*w,0,0],.0128,.116,DEEP,HORIZ),
            cylinder([s*(w+.055),0,0],.0148,.009,GOLD,HORIZ),
            cylinder([s*(w-.055),0,0],.014,.008,GOLD,HORIZ)])
    room['objects']=[object_motion('打气筒把手和活塞',t,a.center,ry(a.barYaw),shaft)]
    return room
def roll_scene(a):
    t=a.t;room=flat_room('双手擀面')
    base=room['blocks'];c=a.boardAt
    base.extend(stand_table(V(c[0],.0,c[2]+.046),a.surface,width=1.18,depth=.684))
    wheaty=[.971,.836,.571];w=.5*a.width
    base.extend(place_parts(c,ry(a.angle),[
      box([0,.014,0],[.571,.028,.497],LINE),
      box([0,.024,0],[.568,.01,.489],BROWN),
      turn_part([0,.029,0],[[0.,.0],[.0,.144],[.009,.157],[.017,.145],[.023,.111],[.023,0.]],wheaty,detail=44)]))
    stem=[cylinder([0,0,0],.0128,2*w+.105,BROWN,HORIZ)]
    for s in (-1.,1.):
        stem.append(cylinder([s*w,0,0],.0128,.112,LINE,HORIZ))
        stem.append(cylinder([s*(w+.051),0.,0.],.015,.013,FLAX,HORIZ))
    length0=max(.064,w-.059)
    hh=length0;b=a.beam
    roller=[turn_part([0.,0.,0.],[[-hh,0],[-hh,.84*b],[-hh+.007,b],[hh-.007,b],[hh,b*.84],[hh,.0]],WOOD,HORIZ)]
    for s in (-1.,1.):
        roller.append(cylinder([s*(hh-.019),0.,0.],b+.0005,.009,LINE,HORIZ))
        roller.append(box([s*(hh-.018),b,.0],[.016,.002,.011],GOLD))
    align=ry(a.barYaw)
    room['objects']=[object_motion('擀面杖握柄',t,a.center,align,stem),
                     object_motion('擀面杖滚筒',t,a.center,align@xyz(a.spin,a.zero,a.zero),roller)]
    return room
def table_scene(a):return pump_scene(a)if a.ispump else roll_scene(a)

