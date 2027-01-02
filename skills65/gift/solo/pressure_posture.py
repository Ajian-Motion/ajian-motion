"""Transform a learned pressure posture to the actual the public skeleton body proportions and handle."""
from pressure_drive import *
from am import EX,EY,EZ,L,T,ID,xyz,align,from_world,blend,angle,unit,dot,cross,smoother
from control import Actor
def capped(y,limit):
    a=abs(y);d=.31*limit
    return np.sign(y)*(np.minimum(a,limit-d)+d*np.tanh(np.maximum(.0,a-(limit-d))/d))
def frame_stack(u):
    v,p=u.body,u.cmd
    # Infer the spine from the pelvis-to-shoulder vector. A direction of the
    # skull-base joint does not identify gaze, so solve head separately.
    lean=np.clip(v.pitch,-.02,1.381)
    side=capped(v.side,1.142)
    forward=unit(V(-np.sin(side)*np.cos(lean),np.maximum(.023,np.cos(side)*np.cos(lean)),np.cos(side)*np.sin(lean)))
    bend=align(EY,forward)
    pelvis=capped(v.hips,1.27)
    twist=capped(v.twist,.958)
    r={0:np.broadcast_to(ID,(u.n,3,3))}
    r[1]=blend(ID[None].repeat(u.n,axis=0),bend,.662)@ry(pelvis)
    r[2]=bend@ry(.378*pelvis+.622*twist)
    r[3]=bend@ry(twist)
    # Clavicle protraction under load. It is limited by the actual collar lengths.
    for j,s in [(6,-1),(32,1)]:
        y=u.part[s]
        dz=np.clip(.112+.161*p.effort+.118*(y.reach-.8),.046,.34)
        tilt=.078*p.effort+.39*(y.elbowHigh+.21)
        r[j]=r[3]@xyz(.0,-s*dz,s*capped(tilt,.235))
    sc=mv(r[1],L[2])+mv(r[2],L[3])+.5*(mv(r[3],L[6])+mv(r[3],L[32])+mv(r[6],L[7])+mv(r[32],L[33]))
    # Correct the overall direction while preserving relative spine articulation.
    delta=align(sc,forward)
    for j in (1,2,3,6,32):r[j]=u.B@delta@r[j]
    # Avoid equating the shoulder-base-to-head vector with face pitch.
    nod=capped(smooth(v.neck-v.pitch,.088*HZ),.53)
    angle0=np.clip(lean*.372+nod*.129+.024,-.065,.481)
    if p.steady:angle0=angle0+u.attend
    gaze=ry(.18*twist+.33*pelvis+.198*u.turn)@xyz(angle0,.0,.193*side)
    head=u.B@gaze
    r[4]=blend(r[3],head,.585);r[5]=head
    for j in (7,33,69,83):
        if j in (7,33):
            s=-1 if j==7 else 1
            # Start from a guided free upper arm when solving the handle.
            for i in range(18):r[j+i]=u.B.copy()
        else:
            for i in range(4):r[j+i]=u.B.copy()
    if p.window:
        from pressure_start import arms_at_rest
        arms_at_rest(u,r)
    return r
def shoulder_positions(r):
    c=mv(r[1],L[2])+mv(r[2],L[3])
    return {-1:c+mv(r[3],L[6])+mv(r[6],L[7]),1:c+mv(r[3],L[32])+mv(r[32],L[33])}
def goals(u,side):
    return u.grip+u.B[:,:,0]*side*(.5*u.cmd.width)
def determine_root(u,r,y=None):
    # A relative reach on a larger source skeleton cannot simply be copied in
    # metres. Both hands constrain the forward limit of the same pelvis.
    posture=u.body
    sh=shoulder_positions(r)
    if y is None:
        y=smooth(posture.hipY*LEG,2.08)
        # Hard cutoffs create a flat spot twice per stride on faster carts.
        y=.467+.016*np.logaddexp(.0,(y-.467)/.016)
        y-=.015*np.logaddexp(.0,(y-LEG-.049)/.015)
    x=capped(smooth(posture.hipX*LEG,2.3),.278)
    local_sh={s:mv(tr(u.B),k)for s,k in sh.items()}
    surface=u.cmd.hand=='surface'
    bias=.036 if surface else (.059 if u.cmd.hand=='rail' else .071)
    reach=max(length(L[8])+length(L[9]),.412)
    cap=reach*.98+bias
    # Keep trunk behind the hands in the moving handle's frame.
    for _ in range(2):
        limits=[]
        for s,k in local_sh.items():
            dx=x+k[:,0]-s*.5*u.cmd.width
            # The minimum horizontal separation prevents a fully collapsed elbow.
            maxrise=np.sqrt(np.maximum(.015,cap**2-dx**2-.113**2))
            limits.append(u.cmd.height+maxrise-k[:,1])
        y=y-smooth(np.logaddexp(0.,(y-np.minimum(*limits))/.006)*.006,2.)
    lowers=[];wants=[];maxs=[]
    for s,k in local_sh.items():
        arm=u.part[s]
        dx=x+k[:,0]-s*.5*u.cmd.width
        dy=y+k[:,1]-u.cmd.height
        dist=np.clip(arm.reach,.515,.962)*reach+bias
        gap=dist**2-dx*dx-dy*dy
        dz=np.sqrt(np.maximum(.0,gap)+.009*np.exp(-np.maximum(.0,gap)/.012))
        hard=np.sqrt(np.maximum(.005,cap**2-dx*dx-dy*dy))
        wants.append(k[:,2]+dz)
        maxs.append(k[:,2]+hard)
    z0=.79*.5*(wants[0]+wants[1])+.21*posture.offset*LEG
    limit=np.minimum(*maxs)
    z=smooth(z0,2.83)
    z-=.008*np.logaddexp(.0,(z-limit)/.008)
    root=u.grip+mv(u.B,V(x,y-u.cmd.height,-z))
    if u.cmd.window and u.cmd.settle:
        from pressure_settle import gate_root
        root=gate_root(u,root)
    elif u.cmd.window:
        from pressure_start import standing_root
        prior=standing_root(u,y)
        root=prior+(root-prior)*u.pause.hold[:,None]
    return root
def make_upper(u):
    r=frame_stack(u)
    origin=determine_root(u,r)
    a=Actor(from_world(origin,r))
    a.heading=u.heading.copy();a.travel_yaw=u.heading.copy()
    return a
def connect_hand(actor,u,sign):
    label=7 if sign<0 else 33
    request=u.cmd
    upper=actor.at(label)
    aim=goals(u,sign)
    a=u.part[sign]
    hint=unit(V(sign*a.elbowOut,a.elbowHigh,a.elbowAhead))
    ray=unit(aim-upper)
    out=mv(u.B,hint)
    out-=dot(out,ray)[:,None]*ray
    natural=mv(u.B,[sign*.796,-.834+.31*request.effort,-.35])
    guide=unit(smooth(out+.232*natural,2.26))
    kw={}
    if request.window:
        from pressure_start import hand_cues
        kw=hand_cues(u,sign)
        if request.hand=='edge' and request.settle and request.clear:
            from pressure_settle import avoid_edge
            aim=aim+avoid_edge(u,sign,kw)
    if request.hand=='rail':
        actor.hold(sign,aim,axis=-sign*u.B[:,:,0],inward=-EY,pole=guide,axis_mode='power',radius=.018,name='横握把手',**kw)
    else:
        normal=mv(u.B,EZ)if request.hand=='surface'else -EY
        axis=unit(mv(u.B,V(.21*sign,.0,1.)))if request.hand=='edge'else unit(mv(u.B,V(.29*sign,1.,.0)))
        kw['close']=kw.get('close',1.)*.76
        actor.hold(sign,aim,kind='flat',axis=axis,inward=normal,pole=guide,solver='plane',name='掌面支撑',**kw)
def connect(actor,u):
    for s in (-1,1):connect_hand(actor,u,s)
    return actor
