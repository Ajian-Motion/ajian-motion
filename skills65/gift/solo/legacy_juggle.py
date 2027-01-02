"""Day 1 three-ball cascade, with the public walk generated on demand."""
from grip12 import *
from objects12 import box,object_motion,turn_part,flat_room,cylinder
from kin12 import convert,ground
from scipy.interpolate import CubicHermiteSpline,PchipInterpolator
from functools import lru_cache
from types import SimpleNamespace
from movement.stride import generate
from assembly import Stage
from control import Actor
HZ=60.
G=9.81
THROW=1./3
AIR=.699
OFFSET=.224
RAD_BALL=.034
HOLD=3.*THROW-AIR
CYCLE=2.*THROW
RADIUS=.462
DRIFT=.362
INK=[.068,.273,.346]
TEAL=[.097,.567,.535]
PAPER=[1.,.945,.794]
GOLD=[.987,.675,.246]
PALETTE=[[.951,.331,.171],[.958,.695,.085],[.023,.462,.643]]
def globe(r):
    # Vary the width of the bands for unambiguous visual tracking of the roll.
    pattern=[(-1.,INK),(-.945,GOLD),(-.904,INK),(-.862,PAPER),(-.836,TEAL),(-.492,[.074,.399,.431]),(-.452,PAPER),(-.397,INK),(-.358,TEAL),(-.185,INK),(-.148,GOLD),(-.088,PAPER),(.088,GOLD),(.148,INK),(.185,TEAL),(.358,INK),(.397,PAPER),(.452,[.074,.399,.431]),(.492,TEAL),(.836,PAPER),(.862,INK),(.904,GOLD),(.945,INK)]
    ys=sorted(set(np.sin(np.linspace(-PI/2,PI/2,57)).tolist()+[z for z,_ in pattern]))
    section=[]
    for z in ys:
        tone=next(v for u,v in reversed(pattern)if u<=z)
        section.append([z*r,r*np.sqrt(max(0,1-z*z)),tone])
    p=turn_part([0.,0.,0.],section,TEAL,detail=64)
    # The axle stripes rotate in the camera's sightline, even in side view.
    return [p]
def small(r,tone):
    p=[]
    for z in np.sin(np.linspace(-PI/2,PI/2,25)):
        p.append([r*z,r*np.sqrt(max(.0,1-z*z)),PAPER if .08<z<.23 else tone])
    return [turn_part([0.,0.,0.],p,tone,detail=32)]
def dispatch(roll):
    # Exactly the Day 1 walking requests used by both original demonstrations.
    walk=generate('walk',.9 if roll else 1.08,7.5,turn=0.,seed=244)
    sec=walk['duration']
    x=convert(np.asarray(walk['poses']),False)
    n=len(x);t=np.arange(n)/HZ;z=t*.0
    orig,r=fk(x)
    root=x[:,:3].copy()
    nominal=.9 if roll else 1.08
    speed=DRIFT if roll else nominal
    floor=V(z,z,speed*t)
    scene=flat_room('平地与滚动球面',-2.35,sec*speed+2.06,5.1)
    scene['objects']=[]
    for s in (-1.,1.):
        for u,w,tone in ((1.283,.018,[.724,.777,.701]),(1.333,.043,[.39,.605,.558])):
            scene['blocks'].append(box([s*u,.0002,speed*sec*.5],[w,.00035,sec*speed+4.31],tone))
        for i in range(-2,int(np.ceil(sec*speed+2.))):
            scene['blocks'].append(box([s*1.233,.0002,i+.01],[.078,.0004,.027],[.552,.712,.62]))
    a=SimpleNamespace(t=t,sec=sec,n=n,speed=speed,nominal=nominal,z=z,floor=floor,roll=roll,x=x,
         b=orig,r=r,root=root,scene=scene,radius=RADIUS if roll else 0.,hands={},balls=[],events=[])
    if roll:ride(a)
    return a
def ride(a):
    t=a.t;root=a.root;r=a.r;z=a.z
    rad=a.radius;v=a.speed;ratio=v/a.nominal
    center=a.floor+EY*rad
    spin=t*v/rad
    a.rollAngle=spin
    a.center=center
    track=object_motion('globe',t,center,xyz(spin,.0,.0),globe(rad))
    a.scene['objects'].append(track)
    # A soft contact shadow that travels with the ball at ground level.
    shadow=[cylinder([.026,.001,.016],.23,.00028,[.733,.771,.695]),
            cylinder([.013,.0016,.009],.154,.00028,[.606,.687,.627]),
            cylinder([0.,.0022,.0],.095,.00028,[.43,.54,.499])]
    a.scene['objects'].append(object_motion('shade',t,a.floor,ID,shadow))
    # With no ground slip the upper surface moves at twice the centre speed.
    # Measured from the centre, the planted shoe advances at +v. Carry the
    # support over the crown and recover toward the next *rear* landing.
    feet=[];axes=[]
    weights=[]
    for s in (-1,1):
        j=leg(s)
        A=r[j+2];B=r[j+3]
        mark=a.b[j+2]+mv(A,[0.,-.074,.037])
        shell=ground(a.b,r,j+2)
        altitude=limit(shell[:,:,1].min(1)-.006,0.,.19,.0027)
        air=smooth(ease(altitude,.004,.073),.019*HZ)
        # Keep lateral edges away from each other. The foot circumference
        # travels with the sphere in stance even when the hip is twisting.
        lat=s*(.056+.70*limit(mark[:,0]*s,.0,.152,.012))
        lng=-(mark[:,2]-a.nominal*t-.015)*ratio
        lng=smooth(limit(lng,-.193,.193,.012),.024*HZ)
        tilt=limit(-np.arcsin(lat/rad),-.309,.309)
        theta=lng/rad
        orient=xyz(theta,0.,0.)@xyz(.0,.0,tilt)
        norm=mv(orient,EY)
        yaw0=limit(yaw(mv(A,EZ))*.57+s*.096,-.34,.34)
        lift=.59*altitude+.023*air
        free=xyz(-.123*air,0.,0.)
        foot=orient@ry(yaw0)@free
        toe=foot@xyz(.063*air,0.,0.)
        ank=center+norm*(rad+.0014+lift[:,None])-mv(foot,[0.,-T[j+2,1]+.001,.039])
        feet.append(dict(s=s,ank=ank,p=z,toe=z,yaw=yaw0,pole=.168*s+.041*np.cos(2*PI*.81*t+s)))
        axes.append((foot,toe));weights.append(1-air)
    share=(weights[1]-weights[0])/(.17+weights[1]+weights[0])
    bias=smooth(share,.087*HZ)
    a.transfer=bias
    depth=-(root[:,2]-a.nominal*t)*.59-.021
    root[:,0]=root[:,0]*.93+.024*bias+.005*np.sin(t*2.43)
    root[:,1]=2.*rad+.801+(root[:,1]-.885)*.853+.006*np.cos(t*2.21)
    root[:,2]=center[:,2]+depth
    # Hips carry the support. Ribcage resists roll and the gaze stays level.
    post=xyz(.061+.029*np.cos(2.369*t),.0,.053*bias)
    r[1]=xyz(.016,.0,-.064*bias)@r[1]
    for j in (2,3,6,32):r[j]=post@r[j]
    a.pay=legs_from_anchors(root,r,feet,HZ,min_angle=.314,soft=.056)
    for j,pair in zip((71,85),axes):
        r[j],r[j+1]=pair
    a.feet=feet
# Reuse the authored hand arc from the earlier three-ball study. All
# event positions are evaluated again in the current moving body frame.
SWING=np.array([0.,-.013,-.024])
DURATION=np.array([.692,.696,.735])
def throw_n(n):return OFFSET+THROW*n+SWING[np.asarray(n)%3]
def catch_n(n):return throw_n(n)+DURATION[np.asarray(n)%3]
def phase(t,s):
    i=np.arange(-12,round(t[-1]/THROW)+14,2)+(0 if s>0 else 1)
    key=np.stack([catch_n(i-3),throw_n(i)],1).ravel()
    norm=np.stack([THROW*i-HOLD,THROW*i],1).ravel()
    u=PchipInterpolator(key,norm)(t)
    return (u+HOLD-(0. if s>0 else THROW))%CYCLE
@lru_cache(1)
def arc():
    # Catch at the outside of the hand path and release at the inside.
    a=np.array([
    [0.,.244,.277,.313, .446,-1.93,-.034],
    [.044,.253,.193,.301,.048,-1.67,-.236],
    [.115,.227,.129,.293,-.637,-.274,-.045],
    [.153,.199,.123,.293,-.832,.031,.038],
    [.216,.141,.150,.299,-.861,.91,.153],
    [.265,.095,.221,.309,-.604,2.011,.197],
    [HOLD,.077,.309,.315,-.449,3.385,.064],
    [.343,.073,.395,.318,.207,.68,.002],
    [.399,.096,.403,.315,.581,-.27,-.02],
    [.511,.164,.372,.308,.554,-.299,.006],
    [.588,.207,.350,.311,.424,-.332,.04],
    [.643,.233,.317,.314,.435,-1.342,-.014],
    [CYCLE,.244,.277,.313,.446,-1.93,-.034]])
    return CubicHermiteSpline(a[:,0],a[:,1:4],a[:,4:],axis=0)
def drive(a):
    t=a.t;r=a.r;root=a.root;z=a.z
    clock=PI*(t-OFFSET)/THROW
    # Attend to an apex ahead of the catch. Do not chase every bead with the head.
    twist=.043*np.sin(clock+.61)+.024*np.sin(t*2.75)
    heft=.018*np.sin(clock*.5-.6)
    r[3]=xyz(.012*np.sin(clock*2.),twist,.015*np.sin(clock+.15))@r[3]
    r[2]=xyz(heft,.62*twist,.009*np.sin(clock+.3))@r[2]
    r[4]=xyz(-.052+.026*np.cos(clock*2.-.33),.046*np.sin(clock+1.31),.021*np.cos(clock+.55))@r[4]
    r[5]=xyz(-.116+.057*np.cos(2.*clock-.38),.108*np.sin(clock+1.33),.036*np.cos(clock+.08))@r[5]
    for s in (-1,1):
        j=wrist(s);ph=phase(t,s);u=ph/CYCLE
        W=arc()(ph)
        anchor=root.copy()
        anchor[:,0]*=.79
        anchor[:,1]=smooth(root[:,1],2.6)+.007*np.sin(2.*clock+.083)
        anchor[:,2]=smooth(root[:,2]-a.floor[:,2],2.2)+a.floor[:,2]
        target=anchor+V(s*W[:,0]+.008*np.cos(t*3.65),W[:,1]+s*.009,W[:,2]+.017*np.cos(t*1.97+.7*s))
        # A cupped palm, fingers trailing on the catch then gently unfurling.
        spin=(u-.437)*2.*PI
        yaw0=-s*(.20+.193*np.cos(spin-.18))
        pitch=.106+.247*np.cos(spin-.833)+.046*np.sin(2.*spin)
        frame=ry(yaw0)@xyz(-pitch,.0,.145*s+.109*s*np.cos(spin-.45))
        ideal=hand_orientation(s,mv(frame,EZ),mv(frame,EY))
        active=z+1.
        old=r.copy()
        r[j-3]=xyz(-.016-.104*np.cos(spin-.467),-.092*s+.092*twist,.042*s*np.cos(spin-.43))@r[j-3]
        # Maintain the grip in the local palm plane. Fingers are solved after the elbow.
        guide=unit(V(s*(.448+.069*np.sin(spin)),z-1.,-.636+z))
        values=contact_arm(root,r,s,target,ideal,guide,active,HZ,.384,.437,.245,1.045,RAD_BALL+.010,.203,.014)
        rr=r[j].copy()
        for k,sd in ((j-2,.023),(j-1,.023)):
            r[k]=soften(r[k],sd*HZ)
        # Smooth the palm and carry each joint's bend rather than freezing the fingertips.
        fore=unit(mv(r[j-1],L[j]))
        r[j]=wrist_cap(s,fore,soften(rr,.025*HZ),.396,.461,.224)
        shape=shape_at(s,'fruit',RAD_BALL,z)
        cup=.204+.515*(1.-ease(ph,.196,.333)+ease(ph,.566,.731))
        cup=mix(cup,.566,ease(ph,.578,CYCLE))
        close=smooth(cup,.034*HZ)
        shape_transition(r,s,shape,old,active,close)
        pivot=estimate(root,r,j)+center_shift(s,r[j],1.045,RAD_BALL+.010)
        forward,normal=palm_directions(s,r[j])
        a.hands[s]=SimpleNamespace(goal=target,position=pivot,tip=estimate(root,r,j),elbow=estimate(root,r,j-1),
             plane=normal,tilt=angle(fore,forward)/RAD,phase=ph,offset=length(pivot-target))
def positions(a):
    t=a.t
    # All contacts are with the *solved* hands. Use a deterministic continuation
    # to cover partial flights already in progress at the edges of the clip.
    def at(s,time,phase):
        if 0.<=time<=a.sec:
            return np.array([np.interp(time,t,x)for x in a.hands[s].position.T])
        u=arc()(phase)
        y=.8+2*a.radius if a.roll else .885
        return [s*u[0],y+u[1]+s*.009,a.speed*time+u[2]-(.02 if a.roll else 0.)]
    for k in range(3):
        where=np.empty((len(t),3));code=np.zeros(len(t));which=np.full(len(t),-1)
        for i in range(k-9,round(a.sec/THROW)+4,3):
            begin=throw_n(i);land=catch_n(i);end=throw_n(i+3)
            if begin>a.sec or end<=0:continue
            s=1-2*(i%2)
            # World velocity includes the performer's translation. The free
            # flight between the known endpoints only experiences gravity.
            drop=np.array(at(s,begin,HOLD))
            arrive=np.array(at(-s,land,0.))
            mask=(t>=begin-1.e-9)&(t<land-1.e-9)
            hold=(t>=land-1.e-9)&(t<end-1.e-9)
            dt=t[mask]-begin
            y=drop+(arrive-drop)*(dt/(land-begin))[:,None]
            y[:,1]+=.5*G*dt*(land-begin-dt)
            where[mask]=y;where[hold]=a.hands[-s].position[hold]
            code[hold]=-s
            which[mask|hold]=i+10
            if .0<=begin<=a.sec:a.events.append([('右抛' if s>0 else '左抛')+' · '+str(k+1),float(begin)])
        assert np.all(which!=-1)
        a.balls.append((where,code,which))
        a.scene['objects'].append(object_motion('ball'+str(k),t,where,xyz(.625*np.cos(k+t*2.),1.825*t,.558*t+k),small(RAD_BALL,PALETTE[k])))
    a.events.sort(key=lambda pair:pair[1])
def play(roll):
    a=dispatch(roll)
    drive(a)
    positions(a)
    body=fixq(from_world(a.root,a.r))
    assert np.all(np.isfinite(body))
    a.body=body
    a.cam=a.floor+V(a.z,.947+1.01*a.radius,.136)
    return body,a

def make_juggle(task,options):
    key=task.removeprefix('juggle.')
    if key not in ('level','globe') or options:
        raise ValueError('Expected one of the two original juggling studies')
    body,a=play(key=='globe')
    stage=Stage('Juggle',Actor(body),scene=a.scene)
    stage.labels(*a.events)
    return stage
