"""Apply an impact field to a standing or half-kneeling the public skeleton skeleton.
Timing and pose prediction are kept separate from contact geometry.
"""
from mallet import *
from am import generate,arr,set_world_parent
from pressure_posture import capped
from reach12 import palm_directions
def base_actor(u):
    c=u.c
    params=getattr(u,'fit',{})
    if not u.kneel:
        split=params.get('split',-.163)*c.hand
        a=Actor.make('stand',seconds=u.t[-1],stagger=float(np.clip(-split,-.24,.24)),
                stance=params.get('width',.27),seed=c.seed,arm=.89,life=.896)
        if abs(split)>.2401:
            # Parameterized step. Solve leg support again for the longer stance.
            from control import _realign
            points={j:a.at(j).copy()for j in (69,70,71,83,84,85)}
            targets=points.copy()
            shift=(split-np.clip(split,-.24,.24))*.5
            targets[71]=points[71]+EZ*shift
            targets[85]=points[85]-EZ*shift
            _realign(a,targets,a.z,points,a.z,a.z)
    else:
        x=generate('kneel',mode='knee',sequence='down',after=u.t[-1]+.436,level=params.get('level',.375),width=params.get('width',.294),
               step=params.get('stride',.476),hands='free',lead_right=c.hand<0,low_life=.551,seed=c.seed)
        a=Actor(x[-u.n:])
    assert len(a.root)==u.n
    a.root-=a.root[0]*[1.,.0,1.]
    if hasattr(u,'footing'):a.root+=u.footing
    a.heading=np.zeros(u.n);a.travel_yaw=np.zeros(u.n)
    return a
def axis(p,b):
    return V(np.sin(b),np.cos(p)*np.cos(b),np.sin(p)*np.cos(b))
def point_look(a,u,head):
    a.r[5]=head
    a.look_at(u.target,on=.647+.281*u.brace,vertical=37.,horizontal=42.,lead=.094,rate=177.,response=.079,name='落点')
def posture(u):
    y=u.base[None,:]+u.delta*u.c.activity
    if u.bench:
        # Stand at a horizontal bench. The horizontal swing examples are
        # kneeling. Lean and support at bench height are an explicit adaptation.
        y[:,15:31]+=np.array([.396,.019,-.016,-.033,.582,.0,.682,.0,.412,0.,.641,.0,.526,.0,.323,.0])-u.base[15:31]
        y[:,31]+=(-.062-u.base[31])
        y[:,9:12]+=np.array([.39,-.852,-.22])-u.base[9:12]
    return y
def pose(u):
    a=base_actor(u);s=u.s;w=u.brace
    y=posture(u);u.stance=y
    d=u.delta*u.c.activity
    params=getattr(u,'fit',{})
    key=u.c.task
    steady=u.kneel
    # The supporting knee is kept in place while the chest moves. Avoid
    # feeding the root a second copy of movement already produced by the base.
    reserve=.55 if u.kneel else .0
    on=reserve+(1.-reserve)*w
    carry=(.015 if key=='low_wall' else .009) if u.kneel else .044
    tilt0=np.clip(y[:,15]*.55,-.114,.785)
    roll0=np.clip(y[:,16]*.14,-.06,.06)
    if steady:
        # Rotate about the line of both femur origins. Their local bind Y/Z
        # offsets match, so the original knee and both soles remain supported.
        rise=tilt0-(.259 if u.flat else .311)
        hip=a.at(69)
        a.r[1]=a.r[1]@xyz(rise*on,.0,.0)
        a.root+=hip-a.at(69)
        if u.c.balance:
            from mallet_balance import kneel_support
            kneel_support(a,u)
    else:
        down=params.get('down',.054 if u.flat else .032)
        reach=params.get('forward',.041 if u.flat else .026)
        a.support(down=(down-d[:,13]*.692)*on,back=(-reach-.836*d[:,14])*on,
               side=s*(params.get('shift',-.021)+.625*d[:,12])*on,pitch=tilt0*on/RAD,
               twist=s*.781*y[:,31]*on/RAD,roll=-s*roll0*on/RAD,heading=.0)
    a.heading=np.zeros(u.n);a.travel_yaw=a.heading.copy()
    lean=y[:,15];side=s*y[:,16];tw=s*y[:,17];bank=s*y[:,18]
    lean=lean+params.get('lean',.057 if u.bench else .0)
    side=side+s*params.get('side',.0)
    tw=tw+s*params.get('twist',-.105 if u.bench else .0)
    desired=axis(lean,side)
    angle0=capped(y[:,27]-.5*lean-.5*y[:,29],.363)
    middle=align(EY,axis(lean-.039,side))@ry(.73*tw+.27*s*y[:,31])
    stem=align(EY,axis(lean+angle0*.838,side+.478*s*(y[:,28]-y[:,16])))@ry(tw)
    spine={2:middle,3:stem}
    for i,j in [(6,-1),(32,1)]:
        strength=.274 if j==-s else .143
        amount=capped((bank+side)*1.32,.297)
        spine[i]=stem@xyz(.0,-j*strength,amount)
    mid=mv(a.r[1],L[2])+mv(middle,L[3])+.5*(mv(stem,L[6]+L[32])+mv(spine[6],L[7])+mv(spine[32],L[33]))
    turn=align(mid,desired)
    for k,r in spine.items():a.r[k]=blend(a.r[k],turn@r,on)
    # Head segment follows the upper back. The direction to the pin is an
    # independently supplied target so a held object is never used as gaze.
    angle1=np.clip(lean+.479*capped(y[:,21]-lean,.472),-.163,1.61)
    neck=align(EY,axis(angle1,capped(side,.125)))@ry(.512*tw)
    a.r[4]=blend(a.r[4],neck,on)
    gaze=np.clip(.422*lean+.38*y[:,25]+.133*y[:,21],-.139,1.18)
    face=xyz(gaze,.15*tw,-.266*side)
    point_look(a,u,blend(a.r[5],face,on))
    return a
def support_hand(a,u):
    c=u.c;k=c.task;s=c.hand
    # Offset of the free palm is a work-surface choice. Keep fingers well
    # outside the strike line. The precise contact point is softly constrained.
    local={
        'bench':(-.149,.782,.374),'ground':(-.048,.074,.472),
        'low_wall':(-.127,.794,.551),'high_wall':(-.124,1.336,.516)}[k]
    goal=np.array(local)*[s,1.,1.]
    if hasattr(u,'footing'):
        goal+=u.footing
        if u.bench:goal[1]=u.mark[1]-c.depth-.027
    u.stand_hand=goal
    if not u.flat:goal[2]=u.mark[2]+c.depth+.003
    if k=='ground':goal[1]=u.mark[1]-c.depth-.006
    inward=u.normal
    pole=[-s*.495,-1.,-.413]
    ray=unit(np.array([-.151*s,.0,1.]))if u.flat else unit(np.array([-.18*s,1.,.0]))
    params=getattr(u,'fit',{})
    if u.flat:
        inward=unit(np.array([.0,-1.,params.get('planeTilt',-.073 if u.bench else .0)]))
        goal[2]+=params.get('supportZ',.0)
        goal[0]+=params.get('braceSide',.0)*s
        if hasattr(u,'footing'):goal[1]+=.008
    if not u.flat:
        # On a wall the fingers, thenar pad, and wrist need not form a flat
        # right angle to the forearm. Tilt the palm and reach with the fingers.
        tilt=params.get('braceTilt',.447)
        upper=params.get('braceTurn',.227)
        inward=unit(np.array([s*upper,-np.sin(tilt),np.cos(tilt)]))
        ray=unit(np.array([s*.077,np.cos(tilt),np.sin(tilt)]))
        goal[2]-=params.get('braceBack',.074*np.sin(tilt)+.008)
        goal[1]+=params.get('braceRise',.026)
        goal[0]+=params.get('braceSide',.0)*s
    a.hold(-s,goal,on=u.brace,close=u.brace*.221,kind='flat',axis=ray,inward=inward,pole=pole,
          solver='plane',name='辅助手')
def connect(a,u):
    c=u.c;s=c.hand
    guide=unit(u.stance[:,9:12]*[s,1.,1.])
    top=a.at(33 if s>0 else 7);ray=unit(u.tool.center-top)
    hint=guide-ray*dot(guide,ray)[:,None]
    natural=np.array([s*.49,-.814,-.271])
    pole=unit(smooth(hint+.275*natural,.034*HZ))
    # The long axis points from the little finger towards the thumb.
    from mallet_grasp import hit_hand
    hit_hand(a,u,pole)
    support_hand(a,u)
