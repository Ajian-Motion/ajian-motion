from approach13 import *
from objects12 import box,ledges,place_parts
import json
def venue(a):
    v=a.v;root=a.x[:,:3]
    z1=float(min(root[:,2]))-2.15
    wall=a.c.scene
    scene=ledges([], [0.],z1,2.45,width=7.42,edges=False,name='追光 · 围栏与转角')
    scene['blocks']+=wall['blocks'][-8:]
    rail=[]
    h=a.q.height;d=a.q.thickness
    def add(v,l,tone):rail.append(box(v,l,tone))
    steel=[.198,.31,.31];moss=[.346,.507,.475];band=[.917,.611,.278]
    add([0.,h-.034,.0],[2.39,.068,d],moss)
    add([0.,h-.01,.0],[2.393,.02,d+.003],band)
    add([0.,.192,0.],[2.25,.065,d*.52],moss)
    for i in np.arange(-5,6):
        add([i*.194,.5*h+.072,0.],[.023,h-.211,.038],steel)
    for s in (-1,1):
        add([s*1.13,.5*h,0.],[.099,h,d],steel)
        add([s*1.13,.031,0.],[.144,.062,d+.133],moss)
        add([s*1.13,h-.106,0.],[.101,.043,d+.003],band)
    scene['blocks']+=place_parts(v.bar-[0.,h,0.],ry(v.yaw),rail)
    for z in np.arange(0,z1,-1.25):
        scene['blocks'].append(box([0.,.00029,z],[7.40,.00066,.009],[.733,.78,.713]))
    for i in (-1,1):
        scene['blocks'].append(box([-1.14+i*2.18,.00023,.5*z1],[.034,.00068,-z1],[.708,.754,.683]))
    return scene
def track(a):
    cam=smooth(a.x[:,:3].copy(),a.q.hz*.145)
    turn=smoother(a.t,a.c.cut+a.delta-.47,a.c.watch+a.delta+.306)
    lead=np.gradient(cam[:,2],a.t)
    cam[:,2]+=.05*lead+.113*turn
    cam[:,1]=.821+.55*(smooth(a.x[:,1],a.q.hz*.175)-.851)+.042*turn
    return cam