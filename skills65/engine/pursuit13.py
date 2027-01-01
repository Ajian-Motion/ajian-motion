"""AC02 performance layer. Art direction and four shot cues are authored;
all arm positions, props, sight line and post-shot settling follow the rig."""
from approach13 import *
from objects12 import cylinder,round_shape,box,place_parts,object_motion,object_tracks,turn_part
from set13 import venue,track
import hashlib,json,sys
def gun_shell():
    # Generic stage prop, dark graphite with a copper index, compact silhouette.
    dark=[.11,.153,.159];blue=[.18,.243,.253];charcoal=[.114,.126,.129];brass=[.878,.549,.206]
    edge=[.299,.342,.334]
    parts=[]
    def add(c,v,r,angle=0.):parts.append(box(c,v,r,rot=xyz(angle,0.,0.).ravel().tolist()))
    add([0,-.007,-.001],[.034,.105,.043],charcoal,.085)
    add([0,-.061,-.005],[.039,.011,.052],dark,.085)
    add([0,.042,.038],[.036,.02,.144],dark)
    add([0,.064,.049],[.035,.033,.189],blue)
    add([0,.083,.123],[.006,.006,.008],brass)
    add([0,.081,-.032],[.024,.005,.015],dark)
    add([0,.028,.065],[.014,.026,.008],dark)
    add([0,.014,.043],[.017,.006,.044],dark)
    add([0,.027,.042],[.008,.017,.005],edge)
    for side in (-1,1):
        add([side*.018,.064,.061],[.002,.006,.077],brass)
        add([side*.0175,-.013,0.],[.002,.061,.03],blue,.085)
        for off in range(5):
            add([side*.0179,.064,-.035+.006*off],[.002,.022,.003],dark,.21)
    parts+=[cylinder([0,.065,.148],.013,.013,dark,xyz(PI*.5)),cylinder([0,.065,.155],.007,.002,[.02,.04,.057],xyz(PI*.5))]
    for obj in parts:
        for key in ('size','c'):
            obj[key][2]*=.892
    return parts
def flashshape(side):
    gold=[.994,.568,.053];hot=[1.,.959,.654]
    spl=[turn_part([0,0,0],[[.0,.009,gold],[.034,.031,hot],[.068,.017,hot],[.147,.0,gold]],gold,xyz(PI*.5),12)]
    for i in range(6):
        a=1.047*i+side*.447
        spl.append(turn_part([0.,0.,.032],[[.0,.0],[.016,.009],[.094 if i%2 else .076,.0]],gold,xyz(0.,0.,a)@xyz(.73),7))
    return spl
def recoil(z,t0,t1,t2):
    rise=smoother(z,.0,t0)
    down=1.-smoother(z,t0,t1)
    curve=rise*down-.134*smoother(z,t0,t1)*(1.-smoother(z,t1,t2))
    return curve
def continue_drive(x,a):
    # The vault exit returns to a generic run. Keep the intent of sprinting
    # across that return. Share the correction up the chain with a lag in
    # the head and extend it only outside the loaded hand interval.
    p,r=fk(x);t=a.t;hz=a.q.hz;u=t-a.v.onset;v=t-a.v.landing
    heading=smooth(np.gradient(x[:,:3],t,axis=0)*[1.,0.,1.],.169*hz)
    direction=unit(heading)
    current=p[4]-p[1]
    theta=np.arctan2(dot(direction,current),current[:,1])
    tend=a.c.cut+a.delta
    take=smoother(u,-.689,-.282)*(1.-smoother(u,-.013,.246))
    catch=smoother(v,-.213,.027)*(1.-smoother(t,tend-.866,tend-.315))
    slow=smooth(theta,.096*hz)
    tilt=.405+.036*smoother(v,.244,.922)
    step=.389-.032*smoother(u,-.283,-.071)
    tilt+=.106*np.exp(-((v-.176)/.153)**2)
    def add(z):return .017*np.logaddexp(.0,z/.017)
    d=limit(1.111*(take*add(step-slow)+catch*add(tilt-slow)),.0,.363,.009)
    d=smooth(d,.046*hz)*np.minimum(1.,(take+catch)*5.)
    q=smooth(yaw(direction),.063*hz)
    for j,amt,delay in [(2,1.11,0.),(3,1.029,.016),(4,.627,.035),(5,.215,.043),(6,.928,.01),(32,.929,.018)]:
        val=np.interp(t-delay,t,d)*amt
        r[j]=ry(q)@xyz(val,0.,0.)@ry(-q)@r[j]
    return fixq(from_world(p[1],r))
def mechanics(a):
    t=a.t;cfg=a.q;hz=cfg.hz;c=a.c
    v=a.v
    body=continue_drive(a.x,a);root=body[:,:3];p,r=fk(body);original={j:k.copy()for j,k in r.items()}
    zero=t*0.;eye=c.out+a.delta;end=c.hide+a.delta;watch=c.watch+a.delta
    cut=a.delta+c.cut;ret=a.delta+c.done
    marks=np.rint((eye+np.array([.102,.299,.667,.838])*cfg.duration)*hz)/hz
    a.shots=marks
    twitch,load,catch=zero.copy(),zero.copy(),zero.copy()
    for when,power in zip(marks,[1.,.832,.94,.922]):
        twitch+=power*recoil(t-when,.057,.172,.268)
        load+=power*recoil(t-when-.023,.072,.181,.305)
        catch+=power*recoil(t-when-.047,.108,.242,.354)
    sweep=smoother(t,marks[1]+.099,marks[2]-.084)
    aimYaw=(.085-.151*sweep+.004*np.sin(7.14*t))
    aimPitch=-.031+.041*sweep+.004*np.sin(11.6*t)
    align_neck=smoother(t,watch-.211,eye-.163)*(1.-smoother(t,end+.003,ret-.072))
    # Higher torso starts first, the dominant shoulder leads the wrist,
    # then the spine absorbs a small counter-rotation as the arm settles.
    coast=smoother(t,watch+.044,eye-.139)*(1.-smoother(t,end+.015,ret-.136))
    fire=smoother(t,watch+.138,eye-.015)*(1.-smoother(t,end-.082,end+.384))
    for j,amp in [(2,.291),(3,.519),(4,.162),(6,.192),(32,.91)]:
        y=-.121*coast+.333*aimYaw*coast+.049*load
        k=.027*coast+.037*load+.031*catch
        r[j]=xyz(-k*amp,amp*y,(-.018*coast+.045*load)*amp)@r[j]
    # Previous hand stays braced while the shoulder blade moves.
    r[5]=combine_rot(r[5],xyz(aimPitch+.023-.019*catch,aimYaw,-.077-.035*sweep),align_neck*.879)
    r[4]=ry(.14*aimYaw*align_neck)@r[4]
    # Anticipatory gaze on the fence, then transition back to forward speed.
    before=v.onset
    scan=smoother(t,before-1.373,before-.59)*(1.-smoother(t,before-.369,before+.223))
    path=smoother(t,before+.19,before+.56)*(1.-smoother(t,v.landing+.071,v.landing+.417))
    r[4]=xyz(.066*scan-.035*path)@r[4]
    r[5]=xyz(.169*scan-.085*path,.08*path,0.)@r[5]
    # Leave the rail hand and its release unchanged. A slight weight transfer
    # moves the opposite shoulder while preserving both original footprints.
    sp=estimate(root,r,33)
    upper0=unit(p[34]-p[33]);lower0=unit(p[35]-p[34])
    rise=smoother(t,v.onset-.416,v.onset+.123)*(1.-smoother(t,v.landing-.083,v.landing+.362))
    h=smooth(np.unwrap(yaw(np.gradient(root,axis=0)*[1.,0.,1.])),hz*.085)
    h=np.where(t<cut-.427,h,np.interp(cut-.427,t,h))
    h=mix(h,.0,smoother(t,cut-.6,cut-.16))
    # Control the carrier arm using the generated elbow rhythm of this run.
    # Fold it through the rail clearance and retain opposite-hand support.
    uy=mv(ry(-h),upper0);ly=mv(ry(-h),lower0)
    upP=limit(.642*sagittal(uy)-.167,-1.122,.301,.106)
    loP=limit(1.128+.212*upP+.132*sagittal(ly),.758,1.397,.089)
    upRun=mv(ry(h),ray(upP,.198+.061*np.cos(t*3.1)+.074*uy[:,0]))
    loRun=mv(ry(h),ray(loP,-.034+.078*ly[:,0]))
    ulin=smoother(t,v.onset+.06,v.landing-.026)
    support=unit(V(.87+.056*ulin,-.484+.703*ulin,-.123-.212*ulin))
    balance=unit(V(.473+.182*ulin,-.219+.205*ulin,.799-.179*ulin))
    upr=unit(combine(upRun,support,rise));low=unit(combine(loRun,balance,rise))
    # Keep the gun to the outside of the turn and away from the face.
    b=smoother(t,cut-.532,cut+.037);wall=c.at+a.delta
    ready=smoother(t,cut+.19,wall+.119)
    fold=smoother(t,end-.081,ret+.054)
    breathe=np.sin((t-wall)*3.821)
    upClose=unit(V(.096-.156*ready+.107*fold,-.929+.04*breathe,-.453+.064*breathe+.149*ready-.015*fold))
    loClose=unit(V(.532-.052*ready+.196*fold,.014+.278*ready+.054*breathe+.103*fold,.827+.023*breathe))
    upr=unit(combine(upr,upClose,b));low=unit(combine(low,loClose,b))
    # Shoulder-dependent reach. The sight stays in front of the eye rather than
    # using a fixed world-space wrist target while the actor leans out.
    centre=estimate(root,r,5)+mv(r[5],np.array([.0,.044,.067]))
    dest=sp+V(.012+.311*aimYaw+.018*load,
        limit(centre[:,1]-.098-sp[:,1],.065,.146,.008)+.018*twitch,
        .384-.031*load+.011*coast)
    g=unit(V(.328+zero,-.929+zero,-.183+zero))
    upAim,loAim,elbow,tip=aim_joint(sp,dest,g,1,straight=.29,fold=2.25,fade=.009)
    extend=smoother(t,watch+.051,eye-.04)*(1.-smoother(t,end-.043,end+.419))
    # The arm comes up in an arc; a lightly bent elbow glides outside the corner.
    upAim=unit(upAim);loAim=unit(loAim)
    trail=4.*extend*(1.-extend)
    upr=unit(combine(upr,upAim,extend)+V(.289*trail,0.*t,-.045*trail))
    low=unit(combine(low,loAim,fire)+V(.126*trail,.158*trail,.0*t))
    upr=unit(smooth(upr,hz*.018));low=unit(smooth(low,hz*.015))
    # Grip frame comes from the AC02 palm and phalanx calibration. The pistol
    # and the hand share a rigid frame through running, recoil and recovery.
    shape=shape_at(1,'shaft',.026,zero+.365)
    hold=align_shape(1,shape,EY,-EX)
    guide=frame(low,EY)
    nominal=align(mv(guide@hold,L[35]),low)@guide
    swingRoll=-.167+.104*np.sin(t*1.65)+.238*rise
    nominal=nominal@xyz(-.039+.024*breathe,0.,swingRoll)
    hit=xyz(aimPitch-.178*twitch,aimYaw+.012*load,-.043+.057*load)
    bore=combine_rot(nominal,hit,fire)
    hand=wrist_cap(1,low,bore@hold,.419,.453,.282)
    arm_vectors(r,1,zero,upr,low)
    # The forearm takes the twist, the wrist holds only the remaining deflection.
    r[34]=align(mv(hand,L[35]),low)@hand
    r[35]=hand
    squeeze=np.vstack([zero+.257+.46*fire+.109*twitch,zero+.948,zero+1.,zero+1.,zero+.926]).T
    shaped_fingers(r,1,shape,zero+1.,squeeze)
    body=fixq(from_world(root,r))
    a.x=body
    a.mount=estimate(root,r,35)+mv(r[35],shape.origin)
    a.ori=hand@tr(hold)
    a.tip=a.mount+mv(a.ori,np.array([0,.065,.1393]))
    a.aim=hit
    a.trigger=fire
    a.target=centre
    a.labels=[['冲刺',0.],['撑栏',a.v.onset+.43*a.v.d],['落地接跑',a.v.landing],
        ['入掩体',cut+.091],['探身',watch+.386],*[[f'第{i+1}次射击',s] for i,s in enumerate(marks)],['撤回',end],['回到掩体',ret]]
    a.events=sorted([ev for ev in a.events if ev[0] not in ('撤回','回到遮挡后')]+a.labels[5:],key=lambda ev:ev[1])
    return a
def decorate(a):
    s=venue(a);t=a.t
    s['objects']=[object_motion('ChaseSidearm',t,a.mount,a.ori,gun_shell())]
    for i,mark in enumerate(a.shots):
        s['objects'].append(object_motion('Spark'+str(i+1),t,a.tip,a.ori,flashshape(i),
            float(mark-.33/a.q.hz),float(mark+.049)))
    return s
def generate(settings=None,debug=False):
    cfg=Pursuit(**settings)if isinstance(settings,dict)else settings or Pursuit()
    a=mechanics(locomotion(cfg));a.scene=decorate(a);a.cam=track(a);a.hz=cfg.hz
    return (a.x,a)if debug else a.x