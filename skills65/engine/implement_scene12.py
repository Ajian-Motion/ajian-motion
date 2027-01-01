"""Original analytic tool geometry in metres, driven by the task frames."""
from objects12 import *
from kin12 import PI,EY,EZ,EX,V,RAD,ry,tr,unit,cross,ID,mv
FLAX=[.92,.724,.422]
LINE=[.56,.349,.219]
COTTON=[.889,.952,.871]
THREAD=[.51,.765,.696]
STEEL=[.306,.378,.386]
ORANGE=[.949,.438,.137]
def shaft_parts(a):
    h=a.handle;gap=a.spacing
    parts=[cylinder([0.,.5*h+.023,.0],.0128,h+.046,WOOD,n=18)]
    def band(y,rad,scale,color):
        parts.append(cylinder([0.,y,0],rad,scale,color,n=18))
    band(.051,.018,.084,DEEP)
    band(.112,.0148,.023,GOLD)
    band(h+.036,.0148,.055,DEEP)
    band(h+.01,.0154,.009,GOLD)
    for y in [h-gap,h]:
        band(y-.016,.0131,.129,GREEN)
        band(y-.076,.0138,.013,GOLD)
        band(y+.048,.0132,.008,GOLD)
    return parts
def head_parts(kind):
    blocks=[]
    def tile(x,y,z,w,h,d,color):
        blocks.append(box([x,y,z],[w,h,d],color))
    def tube(center,r,width,col,axis=1):
        u=np.eye(3)
        if axis==0:u=np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]])
        if axis==2:u=np.array([[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]])
        blocks.append(cylinder(center,r,width,col,u,n=16))
    def oval(x,y,z,r,v,col):blocks.append(round_shape([x,y,z],r,v,col))
    if kind=='mop':
        tile(0.,-.022,0.,.352,.018,.115,GREEN)
        tile(0.,-.033,0.,.373,.021,.129,COTTON)
        tile(0.,-.014,0.,.309,.007,.083,DEEP)
        for s in (-1,1):
            tile(s*.168,-.018,0.,.025,.017,.118,GOLD)
            tile(s*.114,-.024,.0,.017,.027,.132,THREAD)
        for x in np.linspace(-.179,.179,19):
            tile(x,-.036,.0,.009,.015,.139,THREAD if abs(x)>.151 else COTTON)
        tube([0.,-.003,.0],.021,.071,STEEL,0)
        oval(0.,-.004,.0,.023,1.,GREEN)
    elif kind=='sweep':
        # A bound hand broom with fan-shaped bristles.
        for x in np.linspace(-1.,1.,19):
            c=FLAX if abs(x)>.87 or abs(x*9)%3<.82 else WOOD
            r=.059*x
            z=.003*np.cos(34.*x)
            part=box([r,-.064,z],[.009,.095,.046],c)
            co=np.cos(x*.611);si=np.sin(x*.611)
            part['rot']=np.array([[co,-si,0.],[si,co,0.],[0.,0.,1.]]).ravel().tolist()
            blocks.append(part)
        tile(0.,-.015,0.,.111,.036,.051,BROWN)
        tile(0.,-.021,0.,.123,.012,.056,GOLD)
        tile(0.,-.006,0.,.11,.014,.054,DEEP)
        tube([0.,.0,.0],.023,.042,GREEN)
    elif kind=='push':
        tile(0.,-.017,.0,.433,.032,.084,WOOD)
        tile(0.,-.03,.0,.44,.014,.082,DEEP)
        for x in np.linspace(-.208,.208,23):tile(x,-.052,0.,.017,.037,.085,STEEL if abs(x)<.16 else GREEN)
        tube([0.,.0,.0],.019,.083,DEEP,0)
    elif kind=='rake':
        tile(0.,-.004,0.,.374,.017,.026,DEEP)
        for x in np.linspace(-.176,.176,14):
            tile(x,-.035,-.006,.008,.052,.009,STEEL)
            tile(x,-.057,-.011,.008,.009,.018,STEEL)
        tube([0.,.0,0.],.022,.058,BROWN,0)
    return blocks
def yardroom(a):
    planes={'mop':'平板拖把','push':'推帚','sweep':'短扫','rake':'持耙回拉'}
    t=a.t;p=a.p
    room=flat_room(planes[a.tool],-2.369,2.99,5.676)
    pole=a.axis;edge=mv(ry(a.face),EX)
    forward=unit(cross(edge,pole))
    axis=np.stack((unit(cross(pole,forward)),pole,forward),axis=-1)
    arm=object_motion('握杆',t,a.base,axis,shaft_parts(a))
    release=object_motion('工具头',t,a.base,ry(a.face),head_parts(a.tool))
    room['objects']=[arm,release]
    return room

