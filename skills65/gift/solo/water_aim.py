from watering import *
from control import phase
def design(u):
    s=u.s;f=u.f;c=u.c;t=u.t;z=t*0
    # The tip arcs over the top of the container. An arm-length command
    # rather than global coordinates allows changes of side and build.
    alpha=z+.134+.014*np.sin(t*3.28)+.081*u.move
    x=z+.465+.081*s*u.direction
    rz=z+.521-.083*s*u.direction
    yaw=z+.063+.208*s*u.direction
    head=np.broadcast_to([f.X[0],f.soil[0]+.123,f.Z[0]],(u.n,3)).copy()
    ready=z.copy();u.focus=z.copy()
    for k in u.at:
        i=k.i
        q=(t-k.start)/k.dwell
        target=V(f.X[i],f.soil[i]+.08,f.Z[i])
        # Eyes precede the next landing. When the gap takes several
        # steps, allow an intermediate glance in the direction of travel.
        if i:
            step=[m for m in u.moves if m.i==i-1][0]
            head+=(target-[f.X[i-1],f.soil[i-1]+.08,f.Z[i-1]])*smoother(t,step.start-.465/c.cadence,step.start+.286/c.cadence)[:,None]
        base=phase(t,k.start,k.end,rise=.794/c.cadence,fall=.775/c.cadence)
        live=phase(t,k.start,k.end,rise=.739/c.cadence,fall=.618/c.cadence)
        wave=np.sin(q*3.71+k.phase)
        nx=.457-.936*s*f.aim[i]+.026*k.spin-.059*wave
        nz=.715+(f.Z[i]-.70)*1.37+.028*np.sin(3.1*q-.56)+.038*k.spin
        turn=.089-1.068*s*f.aim[i]+.137*wave+.047*k.spin
        tip=RAD*(c.tip+.814*k.spin-1.28*np.cos(q*5.75+.351)+1.66*np.tanh(3.1*q-1.12))
        # Damp secondary variation as the hand changes grip angle.
        x+=(nx-.465)*shift_time(base,.093/c.cadence)
        rz+=(nz-.521)*shift_time(base,.114/c.cadence)
        yaw+=(turn-.063)*base
        alpha+=(tip-.134)*shift_time(live,-.04/c.cadence)
        ready+=base
        u.focus+=live*(k.i+1)
    if c.life>0.:
        import water_rhythm as rhythm
        from water_field import columns
        field=rhythm.state(u)
        w=.069+.752*ready
        d=field[:,:4]
        d=rhythm.soft(d,np.array([.147,.101,.146,.198]))
        x=x+d[:,0]*w
        rz=rz+d[:,1]*w
        alpha=alpha+.548*d[:,2]*w
        yaw=yaw+.65*d[:,3]*w
    if c.step=='loaded':
        tail=shift_time(u.direction,-.105)*s
        x+=.116*tail
        rz-=.103*tail
        yaw+=.126*tail
        alpha+=.025*u.move
    u.b=predict(t,x,rz,alpha,yaw,u.width,u.span,label=c.model)
    if c.life>0.:
        rhythm.apply(u.b,columns,field, .161+.616*ready)
    u.flow=ready;u.gaze=head;u.knob=V(s*x*ARM,z,rz*ARM)
    u.tip=alpha;u.turn=s*yaw
def relaxed(u):
    # The inactive arm is actually free. Small lag in the wrist follows
    # the predicted elbow, rather than keeping a fixed second hand on the can.
    a=u.a;s=-u.s;j=7 if s<0 else 33;r=a.r;t=u.t;z=t*0
    def often(col):
        v=np.asarray(u.b[col])
        return smooth(v,.097*HZ)
    lat=-np.clip(often('freeUpX'),-.386,-.10)
    front=np.clip(often('freeUpZ'),-.322,.116)
    fx=lat+.076*u.move+.021*np.sin(3.49*t+u.c.seed*.24)
    fz=front+.135*s*u.direction+.052*np.sin(2.74*t-.17)*(.34+.66*u.flow)
    upper=unit(V(s*fx,-np.sqrt(np.maximum(.55,1.-fx*fx-fz*fz)),fz))
    upper=unit(shift_time(upper,-.058))
    beta=shift_time(often('freeElbow'),-.066)
    beta+=.102*u.move+.038*np.sin(t*2.42-.58)
    flex=unit(V(-.59*s,z,z+1.))
    flex=unit(flex-dot(flex,upper)[:,None]*upper)
    fore=upper*np.cos(beta)[:,None]+flex*np.sin(beta)[:,None]
    # Pass the free hand outside the hip line. Move the upper arm as
    # well, so the elbow angle stays close to the prediction.
    thigh=69 if s<0 else 83
    ph=a.at(thigh);pk=a.at(thigh+1);limb=unit(pk-ph)
    shoulder=a.at(j)
    test=shoulder+length(L[j+1])*upper+length(L[j+2])*fore
    lengthwise=np.clip(dot(test-ph,limb),.0,.321)
    distance=(test-ph-limb*lengthwise[:,None])[:,0]*s
    add=.012*np.logaddexp(.0,(.132-distance)/.012)
    push=smooth(np.clip(add/ARM,.0,.348),.077*HZ)
    frame=xyz(.0,.0,s*push)
    upper=mv(frame,upper)
    fore=mv(frame,fore)
    flex=mv(frame,flex)
    along=unit(shift_time(fore,-.038)+flex*.038)
    pole=unit(V(-s*(1.+z),z,z-.45))
    from am import basis,reach12
    M=reach12.palm_frame(s)[0]
    hand=basis(M[:,0],M[:,2],along,pole)
    grip12.muscle_arm(r,s,upper,fore,hand,np.ones(u.n),HZ,.028)
    sh=grip12.shape_at(s,'shaft',.026,z)
    grip12.shaped_fingers(r,s,sh,np.ones(u.n),np.clip(.261+.08*np.sin(3.17*t)+.069*u.move,.155,.46))
def outlet(u,palm,m):
    # Aim upstream, before inverse kinematics. Nothing changes the path
    # of released water after an actual droplet has left the spout.
    t=u.t;nozzle=palm+mv(m,END)
    velocity=np.gradient(nozzle,t,axis=0)*.68+mv(ry(u.turn),V(t*0,t*0-.253,t*0+.112))
    origin=nozzle.copy()
    for k in u.at:
        soil=u.f.soil[k.i]
        g=np.array([u.f.X[k.i],soil,u.f.Z[k.i]])
        flight=(velocity[:,1]+np.sqrt(velocity[:,1]**2+19.62*np.maximum(.0,nozzle[:,1]-soil)))/9.81
        err=(nozzle+velocity*flight[:,None]-g)*[1.,0.,1.]
        d=length(err)
        # Keep the internal sweep of the hand; damp only the outer edge.
        r=.075
        a=phase(t,k.start+.027,k.end-.02,rise=.403,fall=.381)
        loss=d*(1.-np.power(1.+(d/r)**4.,-.25))
        high=.096*np.tanh(loss/.096)
        correction=unit(err)*(high*a)[:,None]
        origin-=smooth(correction,.09*HZ)
    return palm+origin-nozzle
def handle(u):
    s=u.s;t=u.t;a=u.a;c=u.c;j=7 if s<0 else 33;f=u.f
    def get(k,lo,hi,w=.051):
        return smooth(np.clip(u.b[k],lo,hi),w*HZ)
    u.knob[:,1]=get('height',.114,.413)*ARM+c.lift+.021*u.move
    if c.step=='loaded':
        u.knob[:,1]+=.029*s*shift_time(u.direction,-.108)
    palm=smooth(a.root,.054*HZ)+u.knob
    # Preferred flexion, elbow plane and roll were trained jointly.
    plane=unit(V(s*get('planeX',-.04,.805),get('planeY',-.74,.064),get('planeZ',-.996,-.435)))
    roll=s*(get('handleRoll',-.24,.213)+.008*np.sin(t*3.19))
    m=ry(u.turn)@xyz(u.tip,.0,roll)
    palm=outlet(u,palm,m)
    u.desire=Rigid(palm,m)
    a.hold(s,u.desire,axis=GRIP,inward=-s*EX,axis_mode='directed',radius=.026,pole=plane,name='壶后握把')
    d=grip12.shape_at(s,'shaft',.026,t*0)
    goal=a.at(j+2)+mv(a.r[j+2],d.origin)
    u.goal=goal;u.delta=length(goal-palm)
    # A small hand mismatch is resolved on the tool side. Never stretch
    # the arm or take support away from the foot.
    m=align(mv(m,GRIP),mv(a.r[j+2],d.axis))@m
    u.can=Rigid(goal,m)
    u.nozzle=u.can.point(END)
    relaxed(u)
    a.look_at(u.gaze,on=.844,lead=.038,rate=168.,vertical=44.)
