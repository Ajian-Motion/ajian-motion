"""Programmed, repeated lever task. An upper grip drives the handle and
a lower supinated grip lifts the load. Only medium-scale motion statistics
enter from the sampling study. No source time series is available at runtime."""
from yard12 import *
from implement_scene12 import STEEL,ORANGE,FLAX,THREAD,COTTON,LINE
from bench_scene12 import HORIZ,tube
from kin12 import set_world_parent
@dataclass
class Earthwork:
    kind:str='dig'
    front:str='left'
    cycles:int=3
    throw:float=35.
    reach:float=1.
    load:float=.59
    width:float=.301
    stagger:float=.39
    spacing:float=.0
    handle:float=1.035
    turn:float=.0
    move:float=.0
    tempo:float=1.
    life:float=.94
    seed:int=869
    hz:int=60
    recovery:float=.928
    def closed(self):
        assert .0<=self.recovery<=1.
        assert self.kind in ('dig','snow')
        assert 1<=self.cycles<=8 and self.front in ('left','right')
        assert -.192<=self.move<=.204 and abs(self.turn)<=43
        assert self.cycles>1 or not(self.turn or self.move)
        assert 16.<=self.throw<=48. and .76<=self.reach<=1.125 and .14<=self.load<=1.1
        assert .231<=self.width<=.368 and .26<=self.stagger<=.469 and .73<=self.tempo<=1.354
        assert self.spacing==.0 or .353<=self.spacing<=.469
        assert .956<=self.handle<=1.116 and .0<=self.life<=1.3 and 30<=self.hz<=120
        return self
def setup(p):
    snow=p.kind=='snow'
    with np.load(model_folder()/'I6/earth.npz',allow_pickle=False)as m:
        period,hand,height,bend=m['calibration'][int(snow)]
    div=.517 if not snow else .571
    time=period*(.917+.138*p.load)
    swap=((p.cycles+1)//2) if abs(p.turn)+abs(p.move)>.006 else 0
    extra=p.recovery*(.115 if snow else .251)
    a=pulse_plan(p.kind,p.cycles,p.hz,p.tempo,p.life,p.seed,swap,.89,
          custom=(time*div,time*(1.-div)+extra),start=.265,end=.38)
    a.phase=.5*(a.i+a.u)
    # Give loaded lift and gravity-assisted return separate time spans.
    # Do not slow the drive into the soil to buy time for the release.
    n0=np.floor(a.phase)
    y=a.phase-n0
    window=PchipInterpolator([0.,.38,.50,.61,.741,.898,1.],[0.,.38,.50,.621,.783,.918,1.])
    weight=p.recovery*(.73 if snow else 1.)
    a.phase=mix(a.phase,n0+window(y),weight)
    a.tool=p.kind;a.p=p;a.snow=snow;a.sg=1 if p.front=='left'else -1
    a.handle=p.handle;a.spacing=p.spacing or hand;a.stagger=p.stagger;a.width=p.width
    a.height=height;a.bend=limit(bend,42.,66.,1.0)
    a.knots=np.array([.0,.092,.241,.384,.481,.632,.739,.812,.927,1.])
    a.knots[8]+=.022*p.recovery
    # In the snow task the blade travels along the ground before rising.
    a.chest=wave(a,[.055,.0,.345,.917,1.,.641,.28,.131,.107,.055],.055)
    a.hips=wave(a,[.164,.11,.526,.861,1.,.614,.248,.093,.081,.164],.102)
    active=smooth(.172*a.hips,.052*p.hz)
    if swap:
        base=a.period.copy()
        # Open the new stance only after the shovel is unloaded. The
        # swap horizon depends on the step distance, not the shovel size.
        a.period=base.copy()
        a.period[2*swap-1]=mix(base[2*swap-1],.868/p.tempo,p.recovery)
        a.period[2*swap]=mix(base[2*swap],.704/p.tempo,p.recovery)
    plant_transfer(a,a.sg,p.width,p.stagger,active,swap,p.turn,p.move,.17)
    if swap:a.period=base
    a.hub=a.move
    return a
def wave(a,values,dt=.0):
    grid=np.r_[-.21,np.concatenate([a.knots[:-1]+k for k in range(a.n)]),a.n,a.n+.19]
    y=np.r_[values[0],np.tile(values[:-1],a.n),values[-1],values[-1]]
    y0=PchipInterpolator(grid,y)(a.phase)
    return warp_ahead(y0,a.hz,dt,.037)
def handle(a):
    p=a.p;s=a.sg;g=a.chest;z=a.zero;L=a.handle
    work=lambda v:wave(a,v,.0)
    lane=work([.0,.036,.012,-.051,-.086,.118,.72,1.,.19,.0])
    reach=p.reach*(1.+.025*vary(a,1))
    alpha=work([58.,62.,56.,43.,32.,23.,11.,7.,37.,58.])
    tilt=work([.008,.021,.041,.0,-.027,.065,.277,.912,.302,.008])
    if a.snow:
        alpha=work([40.,41.,37.,32.,30.,24.,11.,6.,29.,40.])
        tilt*=.81
        forward=work([.136,.089,.236,.454,.481,.246,.16,.178,.159,.136])
        level=work([.818,.846,.769,.678,.634,.693,.854,1.024,.843,.818])
    else:
        forward=work([.268,.271,.296,.298,.207,.116,.133,.162,.215,.268])
        level=work([1.097,1.182,1.046,.819,.635,.761,.91,1.056,1.037,1.097])
    radius=abs(tilt)*(.174 if a.snow else .108)
    crossing=work([.091,.117,.042,.0,.0,.094,.325,.338,.151,.091])
    level+=.014*vary(a,3)*(.92-g)+.075*a.hop
    beta=(-.043+.749*p.load*.07)*g
    signed=(-31.-4.1*g-p.throw*lane+1.832*vary(a,0))*RAD*s
    upper=work([.186,.181,.202,.216,.224,.215,.16,.165,.194,.186])
    az=a.h+signed
    shaft=limit((alpha*RAD)+beta,.082,1.21,.02)
    a.lane=(signed+32.*RAD*s)
    up=mv(ry(az),V(z,np.sin(shaft),-np.cos(shaft)))
    rack=mv(ry(az),EX)
    ortho=np.stack((rack,up,unit(cross(rack,up))),axis=-1)
    rot=ortho@ry(-s*tilt)
    # Blade corners determine a continuous floor envelope. The heel and
    # tip can contact the ground at different times as the load tips.
    width=.194 if a.snow else .112
    points=[V(i*width,y,f)for i in [-1.,1.]for y,f in [(-.223,.039),(-.005,-.012)]]
    floor=np.max(np.column_stack([-mv(rot,j)[:,1]for j in points]),1)+.003
    necessary=floor+L*up[:,1]
    if a.snow:
        touch=work([.02,.0,.823,1.,1.,.017,.0,.0,.0,.02])
        level=mix(level,necessary-.031,touch)
    level=necessary+.012*np.logaddexp(0.,(level-necessary)/.012)
    if not a.snow:
        # Give the upper hand space to lower the shaft as the chest
        # pitches forward. A long handle used to fold the elbow back
        # beyond a comfortable grip when the stance was very short.
        allowance=limit(.072+.427*(L-1.035)+.178*(.954-p.reach),.055,.118,.005)
        forward+=allowance*work([.0,.16,.927,.972,.467,.037,.0,.0,.0,.0])
    a.top=a.move+mv(a.axes,V(s*upper,level,forward*reach))
    a.grip=a.top-a.spacing*up;a.base=a.top-L*up
    a.rot=rot;a.axis=up;a.wave=lane;a.face=az;a.lower=floor
    a.requests={}
    for side in (-1,1):
        front=side==-s
        offset=a.h+.611*a.lane
        if front:
            # Underhand: thumb towards the blade, palm rotated up/inside.
            goal=a.grip
            axis=-up
            inside=mv(ry(offset),V(-.613*side,.824+z,.13))
            pole=mv(ry(offset),V(.921*side,-.707-.094*g,-.83))
        else:
            # Push the horizontal crossbar at the end of the D handle.
            goal=a.top
            axis=-side*rot[:,:,0]
            inside=mv(ry(a.h-.244*s),V(-.32*side,-.823+z,-.337))
            pole=mv(a.axes,V(.865*side,-.321-.21*g,-1.031))
        a.requests[side]=simple_request(goal,axis,inside,pole,bend=.256,smooth=.023,tilt=-.345)
    a.sensors=guesses(a)
    a.policy=body_response(*a.sensors,a.feet,a.h,a.hz)
def respond(a):
    p=a.p;s=a.sg;g=a.chest;k=a.hips;tool=a.wave;z=a.zero
    def term(j,d):return limit(a.policy[j]-np.mean(a.policy[j]),-d,d,.081*d)
    throw=warp_ahead(tool,a.hz,.124,.071)
    breathe=(.7*np.sin(a.t*3.24)+.3*np.cos(2.4*a.t+.5*p.seed))*p.life
    scale=.69+.31*p.load
    adv=(-.024+.113*k)+.424*term('advance',.094)
    if a.snow:adv+=.059*k
    lift=a.height*(.712+.235*p.load)
    a.nominal=a.move+mv(a.axes,V(s*(.017-.056*k-.043*throw)+.428*term('shift',.074),
         .871-lift*k-.173*term('lower',.092)+.004*breathe,adv))
    a.nominal+=p.recovery*footing_bias(a,.081)
    a.pitch=(21.+(.775*float(a.bend)-5.2)*g*scale+2.13*breathe+.313*term('lean',16.)-4.55*throw)*RAD
    if a.snow:a.pitch+=.079
    a.hipPitch=RAD*(10.6+26.*k+.184*term('lean',18.)-5.21*throw)
    a.turn=RAD*(s*(17.+3.*k-.515*throw*p.throw)+.396*term('pelvis',24.))
    a.twist=RAD*(s*(28.-3.*g-.911*throw*p.throw)+.39*term('twist',22.))
    a.roll=RAD*(s*(8.1+9.7*g-7.521*throw)+.21*term('slope',9.1)+1.02*breathe)
    a.rollHip=RAD*s*(3.6+1.8*k-3.7*throw)+.004*breathe
    a.side=RAD*(-s*(4.4+1.8*k+6.1*throw)+.411*term('side',11.))
    a.correction=V(z,z,z);a.bendAdj=z.copy();a.twistAdj=z.copy()
    target=a.base+.06*a.axis
    a.target=warp_ahead(target,a.hz,.129,.147)
    a.target[:,1]+=.164
def transfer(a,room):
    # A compact load occluded by the leading edge, carried along the blade,
    # then released on the decelerating section of the swing. Gravity in m/s².
    from objects12 import object_motion,round_shape
    from kin12 import blend,ID
    tone=[.749,.842,.881]if a.snow else[.494,.289,.176]
    light=[.884,.943,.961]if a.snow else[.641,.402,.255]
    lo=.062 if a.snow else .047
    w=.143 if a.snow else .082
    for k in range(a.n):
        def at(u):return int(np.argmin(abs(a.phase-k-u)))
        first=at(.43)
        h=.045+.024*a.snow
        blocks=[round_shape([0.,0.,0.],.135+(.09 if a.snow else .0),.37,tone),
                round_shape([.052,.006,-.052],.100+(.05 if a.snow else .0),.49,light)]
        center=a.base[first]+mv(a.rot[first],np.array([0.,-.216,.048]))
        center[1]=.003
        if k==0 or np.linalg.norm(flat(center)-flat(old))>.143:
            from objects12 import place_parts
            patch=round_shape([.0,-.008,.0],.421 if a.snow else .289,.061,[.837,.901,.922] if a.snow else [.661,.477,.333])
            room['blocks'].extend(place_parts(center,ID,[patch]+blocks))
            old=center
        for ix,sign in enumerate((-1.,1.)):
            release=at(.761+.012*ix)
            if release<=first+1:continue
            point=(a.base+mv(a.rot,V(sign*w*.467,-.128,a.zero+.067)))
            time=a.t
            base=a.t[release]
            v=(point[release]-point[release-2])*(a.hz*.5)
            # Keep throw speed compatible with the shorter grip when tempo varies.
            v=limit(v,-1.93,1.93,.081)
            v+=mv(ry(a.h[release]),V(-a.sg*(.20+ix*.111),.09,.057))
            fallen=.03
            fall=(v[1]+np.sqrt(v[1]**2+2.*9.81*max(.01,point[release,1]-fallen)))/9.81
            elapsed=np.clip(time-base,0.,fall)
            free=point[release]+elapsed[:,None]*v-.5*9.81*(elapsed[:,None]**2)*EY
            # Show the same clod at its rest position, on the blade, and
            # beyond the outgoing hand. A short scatter at landing breaks it up.
            during=smoother(time,a.t[at(.359)],a.t[first]+.081)
            rest=center+np.array([sign*w*.48,h,.0])
            p=mix(rest,point,during[:,None])
            p[release:]=free[release:]
            slide=smoother(time,base+fall,base+fall+.122)
            p+=slide[:,None]*np.array([.056*v[0],-.007,.072*v[2]])
            spin=blend(np.broadcast_to(ID,a.rot.shape),a.rot@xyz(np.pi/2),during)
            spin[release:]=spin[release]@xyz(-elapsed[release:]*3.,.0,sign*elapsed[release:]*2.5)
            spin=blend(spin,np.broadcast_to(ID,a.rot.shape),smoother(time,base+.74*fall,base+fall+.046))
            bits=[round_shape([0.,.0,0.],lo,.71,light if ix else tone),
                  round_shape([0.,.0,.046],lo*.828,.755,tone)]
            room['objects'].append(object_motion(('雪' if a.snow else '土')+str(2*k+ix+1),time,p,spin,bits))
def draw(a):
    from objects12 import box,cylinder,object_motion,flat_room
    w=.197 if a.snow else .114
    blade=GREEN if a.snow else STEEL
    L=a.handle
    main=[cylinder([0.,(L-.094)/2,0.],.0128,L-.094,WOOD,n=16),
        cylinder([0.,.059,.0],.019,.177,DEEP,n=17),
        cylinder([0.,.138,.0],.02,.016,GOLD,n=17),
        cylinder([0.,L-a.spacing,.0],.013,.136,GREEN,n=18),
        cylinder([0.,L-a.spacing-.074,.0],.014,.011,GOLD,n=18),
        cylinder([0.,L-.133,0.],.018,.076,DEEP),
        cylinder([0.,L,.0],.0128,.157,ORANGE,HORIZ)]
    for s in (-1,1):
        main.extend([tube([0,L-.113,.0],[s*.076,L-.056,0.],.009,DEEP),
              tube([s*.076,L-.057,.0],[s*.076,L,.0],.009,DEEP)])
    for i in range(6):
        dy=(i+.5)*.037
        part=box([0.,-dy,.0+dy*.192],[w*(1.84+min(.16,.1*i)),.04,.013],blade)
        part['rot']=xyz(-.191).ravel().tolist()
        main.append(part)
    main.append(box([.0,-.222,.041],[w*2,.017,.012],GLAZE if a.snow else GOLD))
    for s in (-1,1):
        q=box([s*w*.931,-.106,.04],[.012,.212,.041],DEEP);q['rot']=xyz(-.191).ravel().tolist();main.append(q)
    room=flat_room('铲雪' if a.snow else'掘土')
    room['objects']=[object_motion('铲子',a.t,a.base,a.rot,main)]
    transfer(a,room)
    return room
def dig(spec,debug=False):
    if isinstance(spec,dict):spec=Earthwork(**spec)
    a=setup(spec.closed());handle(a);respond(a);balance(a)
    a.scene=draw(a);a.events=[]
    for k in range(a.n):
        for u,name in [(.39,'入地'if not a.snow else '前推'),(.62,'提起'),(.788,'转腕卸下')]:
            a.events.append([name,round(float(np.interp(k+u,a.phase,a.t)),4)])
    x=fixq(from_world(a.root,a.r))
    assert np.isfinite(x).all()
    return (x,a)if debug else x
