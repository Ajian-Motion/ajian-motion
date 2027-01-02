"""Procedural training bike and lane markers for the optional 6.5 viewer."""
from swimmer import SEA
import numpy as np
from kin12 import EX,EY,EZ,ID,align,frame,length,xyz,quat,qtime,V,mv
from cadence import TAU

def Rigid(x,r):
    return np.column_stack((x,qtime(quat(r))))
class Shapes:
    def __init__(self):
        self.objects = {}
    def add(self,name,track,parts):
        n=len(track)
        assert len(parts)>0 and track.shape==(n,7)
        self.objects[name] = dict(shape="assembly",parameter=1,parts=parts,
               xyz_xyzw=track.round(6).tolist(),scale=[[1,1,1]]*n)
def still(parts):
    out=Shapes()
    out.add("environment",np.array([[0.,0.,0.,0.,0.,0.,1.]]*2),parts)
    return out.objects
def water(sw):
    return still(pool("training",sw.path,sw.water)['blocks'])

# Geometry functions are added by the local builder.
def box(center,size,color,turn=0.,**extras):
    rec=dict(c=np.round(center,6).tolist(),size=np.round(size,6).tolist(),rgb=list(color))
    if turn:rec['turn']=round(float(turn),6)
    return dict(rec,**extras)
def turn_part(center,profile,tone,spin=None,detail=32):
    q=max(v[1]for v in profile)
    part=box(center,[2.*q,max(x[0]for x in profile)-min(x[0]for x in profile),2.*q],tone,facets=detail,profile=profile)
    if spin is not None:part['rot']=np.asarray(spin).reshape(-1).round(7).tolist()
    return part
def cylinder(center,radius,length,tone,spin=None,n=26):
    h=.5*length
    return turn_part(center,[[-h,.0],[-h,radius],[h,radius],[h,.0]],tone,spin,n)
INK=[.155,.232,.233];IRON=[.276,.352,.355];STEEL=[.589,.66,.63];BLUE=[.126,.394,.527]
JADE=[.098,.479,.428];PINE=[.092,.317,.303];LEAF=[.476,.621,.305];GOLD=[.874,.623,.242]
SUN=[.988,.73,.3];MILK=[.978,.94,.83];CLAY=[.789,.322,.207];LIME=[.708,.76,.385]
SAND=[.907,.762,.527];OAK=[.757,.538,.328];BARK=[.484,.293,.176];PLUM=[.487,.204,.212]
SKY=[.496,.754,.769];PEACH=[.957,.555,.344];COAL=[.12,.121,.129];MOSS=[.418,.54,.417]
PAIR=(-1,1)

def block(c,size,tone,basis=ID):
    return box(c,size,tone,rot=np.asarray(basis,float).round(7).reshape(-1).tolist())
def rod(a,b,r=.014,tone=IRON,facets=14):
    a=np.asarray(a,float);b=np.asarray(b,float)
    if length(b-a)<1.e-6 or r<=0:raise ValueError('invalid rod')
    return cylinder((a+b)*.5,r,length(b-a),tone,align(EY,b-a),n=facets)
def bead(at,r,tone,vertical=1.,facets=20,basis=ID):
    u=np.linspace(-np.pi*.5,np.pi*.5,13)
    return turn_part(at,np.column_stack((vertical*r*np.sin(u),r*np.cos(u))).round(6).tolist(),tone,basis,facets)
def line(pts,r,tone,facets=10):
    return [rod(a,b,r,tone,facets)for a,b in zip(pts,pts[1:])]
def loop(center,axis,radius,width,depth,tone,*,n=24):
    if not radius>width>0.:raise ValueError('ring width must be less than radius')
    r,i,h=radius,radius-width,.5*depth
    return turn_part(center,[[-h,i],[-h,r],[h,r],[h,i],[-h,i]],tone,align(EY,axis),n)
PALE=[.756,.901,.897];WASH=[.862,.964,.935];JADE=[.15,.55,.60];INK=[.098,.352,.435]
IVORY=[.995,.972,.854];SUN=[.99,.553,.273]
def pool(name,path,water=SEA):
    lo,hi=np.floor(path[:,2].min())-3.6,np.ceil(path[:,2].max())+3.6
    x1,x2=path[:,0].min()-3.,path[:,0].max()+3.
    span=hi-lo
    scene={}
    scene['water150']=float(water)
    p=scene['blocks']=[]
    def put(c,d,col):p.append(block(c,d,col))
    mid=.5*(hi+lo);m=.5*(x1+x2)
    put([m,-.033,mid],[x2-x1+1,.066,span],PALE)
    for z in np.arange(np.ceil(lo),hi,.84):
        put([m,.00055,z],[x2-x1,.001,.012],WASH)
    for a in np.arange(np.ceil(x1),x2,.84):
        put([a,.00056,mid],[.012,.001,span],WASH)
    put([0.,.00127,mid],[.124,.001,span],JADE)
    for z in np.arange(0.,hi,2.5):
        put([0.,.0021,z],[.42,.001,.076],INK)
    lane=max(1.38,-path[:,0].min()+.92)
    # The float line and small water marks keep the waterline legible from
    # either side. The water itself is open so that all four limbs are visible.
    for a in [-lane]:
        p.append(rod([a,water,lo],[a,water,hi],.009,JADE,10))
        for j,z in enumerate(np.arange(lo+.12,hi-.1,.334)):
            p.append(rod([a,water,z-.14],[a,water,z+.14],.039,(IVORY if j%4 else SUN),12))
    return scene
MINT=[.183,.683,.620];TEAL=[.048,.396,.377];PEARL=[.968,.943,.835];GOLD=[.99,.604,.216]
BLACK=[.121,.160,.198];RUBBER=[.172,.190,.231];BROWN=[.408,.235,.143]
SLATE=[.31,.372,.390];ALLOY=[.697,.731,.732];COPPER=[.789,.445,.206]
def rims(r):
    basis=align(EY,EX)
    a=[turn_part([0.,0.,0.],[[-.022,r-.031],[-.021,r-.014],[-.014,r-.004],[0.,r],[.014,r-.004],[.021,r-.014],[.022,r-.031]],RUBBER,basis,56),
       loop([0.,0.,0.],EX,r-.018,.008,.045,PEARL,n=48),loop([0.,0.,0.],EX,r-.029,.017,.034,BLACK,n=56),
       loop([0.,0.,0.],EX,r-.031,.003,.036,ALLOY,n=56),rod([-.049,0,0],[.049,0,0],.021,SLATE,16)]
    for j in range(16):
        angle=TAU*j/16
        s=float((-1)**j)
        end=[0.,(r-.044)*np.cos(angle),(r-.044)*np.sin(angle)]
        a.append(rod([s*.037,0.,0.],end,.0028,SLATE,6))
    for q in (1,-1):
        a.append(block([.0,(r-.092)*q,0.],[.018,.029,.068],GOLD))
    return a
def frame_parts(spec):
    s=spec
    h=s.radius-s.bracket_height
    bb=np.array([0.,0.,0.])
    saddle=np.array([0.,s.seat_height-.094,-s.seat_back-.023])
    top=.714*saddle
    crown=np.array([0.,.277,s.front-.131])
    ht=np.array([0.,min(.418,s.bar_height-.07),s.front-.179])
    rear=np.array([0.,h,-s.rear])
    g=[rod(bb,top,.026,TEAL),rod(bb,crown,.034,MINT),rod(top,ht,.023,TEAL),
       rod(crown,ht,.031,TEAL),rod(top,saddle,.016,SLATE),
       rod(.702*saddle,.733*saddle,.026,BLACK),
       rod(.8*crown,.828*crown,.0357,PEARL),rod(.846*crown,.869*crown,.0358,GOLD),
       rod([-.058,0.,0.],[.058,0.,0.],.034,SLATE),bead(saddle,.092,BROWN,vertical=.214),
       rod(saddle+[0.,.001,.012],saddle+[0.,.002,.113],.022,BROWN),
       rod(saddle+[0.,-.024,-.03],saddle+[0.,-.024,.079],.008,SLATE),
       rod(saddle+[0.,-.033,-.09],saddle+[0.,-.033,-.125],.016,[.914,.315,.176]),
       bead(top,.027,TEAL)]
    for k in (-1.,1.):
        a=rear+[.056*k,0.,0.]
        g+=[rod(a,bb+[.043*k,0.,0.],.014,TEAL),rod(a,top,.012,MINT),bead(a,.019,SLATE)]
    g+=[rod(rear+.064*EX+.045*EY,[.064,.077,0.],.005,SLATE),rod(rear+.064*EX-.045*EY,[.064,-.077,0.],.005,SLATE),
        loop(rear+.064*EX,EX,.049,.022,.012,SLATE)]
    return g
def steering(s):
    h=s.radius-s.bracket_height
    crown=np.array([0.,.277,s.front-.131]);center=np.array([.0,s.bar_height,s.bar_reach])
    ht=np.array([0.,min(.418,s.bar_height-.07),s.front-.179])
    hub=np.array([0.,h,s.front])
    out=[rod(ht,center-.047*EY,.018,SLATE),rod(center-.047*EY,center,.017,SLATE),
         rod(center-.044*EX,center+.044*EX,.016,BLACK),rod(center+.017*EZ,center+.063*EZ,.024,PEARL,18)]
    for k in (-1.,1.):
        end=center+k*s.grip_span*EX-.014*EZ
        handle=center+.093*k*EX
        y=crown+.043*k*EX;v=hub+.058*k*EX
        out+=line([center,handle,end+.052*k*EX],.012,SLATE)
        out+=[rod(end-.068*k*EX,end+.061*k*EX,.0161,BLACK,16),rod(end+.061*k*EX,end+.074*k*EX,.0163,GOLD,16),
              rod(end-.062*k*EX,end+np.array([k*.012,-.027,.041]),.0065,SLATE),
              rod(crown,y,.022,TEAL),rod(y,v,.018,MINT),rod(y,.39*y+.61*v,.021,TEAL)]
    return out
def bicycle(trip):
    s=trip.shape
    shape=trip.bike;origin=trip.origin
    c=trip.control
    rr=trip.bike@c.bar
    sc=Shapes()
    sc.add('车架',Rigid(origin,shape),frame_parts(s))
    base=np.array([0.,.277,s.front-.131])
    bar_offset=origin+mv(shape,base)-mv(rr,base)
    # Steering pivots around the stem. Center the bar object to match the
    # contact solve rather than letting the grip slide on a curve.
    offset=origin+mv(shape,c.center)-mv(rr,c.center)
    sc.add('车把',Rigid(offset,rr),steering(s))
    wheel_assembly=rims(s.radius)
    rear=np.array([0.,s.radius-s.bracket_height,-s.rear])
    hub=np.array([0.,s.radius-s.bracket_height,s.front])
    sc.add('后轮',Rigid(origin+mv(shape,rear),shape@xyz(trip.wheel)),wheel_assembly)
    sc.add('前轮',Rigid(offset+mv(rr,hub),rr@xyz(trip.wheel)),wheel_assembly)
    crank=[loop([.064,0.,0.],EX,.082,.016,.012,SLATE,n=32),rod([-.058,0.,0.],[.058,0.,0.],.017,ALLOY)]
    for side in (-1,1):
        a=EX*.066*side
        b=a-EY*s.crank_length*side
        crank+=[rod(a,b,.014,SLATE),rod(b,b+EX*side*(s.pedal_width-.066),.009,ALLOY)]
        f=c.feet[side]
        pad=[block([.0,.0,.0],[.105,.025,.091],BLACK),block([.0,.002,.046],[.085,.012,.006],GOLD)]
        sc.add(('左'if side==-1 else'右')+'脚踏',Rigid(origin+mv(shape,f.point),shape@f.foot),pad)
    sc.add('曲柄',Rigid(origin,shape@xyz(trip.phase)),crank)
    return sc.objects
