"""Geometry and contact reports for authoring offline the public skeleton clips."""
from pathlib import Path
import numpy as np
from am import (clock, HZ, length, ID, EX, EY, EZ, RAD, tr, mv, align, fixq)
from am import (body12,box,turn_part,cylinder,flat_room,round_shape,stand_object,place_parts,object_motion,
                degrees,ry,unit,Body,V,vec,Rigid,tail,ids,par,quat,fk,arr)
from blocks12 import ledges
from control import Actor

# Warm cedar, linen and jade. Geometry is authored in object metres.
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
def canvas_ball(radius=.102,tone=CLAY,mark=MILK):
    return [bead([0,0,0],radius,tone,facets=30)]+[loop([0,0,0],v,radius+.0008,.0024,.0055,mark,n=40)for v in (EX,EY,EZ)]
def wheel(radius=.155,width=.044):
    p=[loop([0,0,0],EX,radius,radius*.23,width,INK,n=34),loop([0,0,0],EX,.795*radius,.103*radius,width*.82,GOLD,n=34),
       rod([-width*.604,0,0],[width*.604,0,0],.213*radius,STEEL)]
    for phi in np.arange(7)*2*np.pi/7:
        p.append(rod([0,0,0],[0,.74*radius*np.sin(phi),.74*radius*np.cos(phi)],.045*radius,IRON))
    p.append(box([0,.845*radius,0],[width+.001,radius*.079,.049*radius],OAK))
    return p

class Stage:
    """One clock for actors, articulated objects, visibility and author events."""
    def __init__(self,name,actor,*others,scene=None,space=None):
        self.actors=[actor,*others]
        self.n=actor.n;self.t=actor.t;self.seconds=self.t[-1];self.events=[]
        if len(self.actors)>3 or any(a.n!=self.n for a in self.actors):
            raise ValueError('expected one to three synchronised actors')
        if scene is None:
            if space is None:
                loc=np.concatenate([a.root for a in self.actors])
                lo=float(loc[:,2].min())-3;hi=float(loc[:,2].max())+3
                width=max(float(abs(loc[:,0]).max())*2+6,6.)
                space=lo,hi,width
            scene=flat_room(name,*space)
        scene['name']=name
        scene.setdefault('objects',[])
        self.scene=scene
        self.meta={}
    def add(self,name,obj,parts,*,show=None,hide=None):
        if len(obj.center)!=self.n:raise ValueError('wrong prop length '+name)
        if any(x['name']==name for x in self.scene['objects']):raise ValueError('duplicate prop '+name)
        entry=object_motion(name,self.t,obj.center,obj.rotation,parts,show,hide)
        self.scene['objects'].append(entry)
        return self
    def put(self,parts,center=None,rotation=ID):
        self.scene['blocks'].extend(parts if center is None else place_parts(center,rotation,parts))
        return self
    def labels(self,*pairs):
        self.events.extend([[str(k),float(v)]for k,v in pairs])
        return self
