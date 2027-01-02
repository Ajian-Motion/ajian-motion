"""Rigid two-grip tool, contact and reach.
+Y is along the shaft from the rear grip to the blade. +Z points away
from the material-carrying face. Dimensions are in metres.
"""
from spade import *
def sweep(angle,incline):
    return mv(ry(angle)@xyz(incline,.0,.0),EZ)
def lifted(x,a):
    return a*np.logaddexp(.0,x/a)
def direction(u):
    c=u.c
    raw=u.get('direction')
    samples=raw[u.highs]
    # Apply a directional command near release. Away from it preserve the
    # natural backswing, including in the other direction before the scoop.
    jump=u.inputs[:,0]*RAD-np.interp(u.t,u.t[u.highs],samples)
    weight=wave(u.phase,.426,.115)
    angle=raw+weight*capped(jump,.726)
    if u.fit.get('limit_yaw',False):
        sign=np.sign(c.discharge or 1.)
        cap=abs(u.inputs[:,0])*RAD+u.fit['limit_yaw']*RAD
        angle=angle-sign*lifted(sign*angle-cap,3.71*RAD)
    return angle
def blade_height(a,u,rear,pitch):
    raw=rear[:,1]-np.sin(pitch)*u.c.handle
    xm=wrap(u.phase*2.*np.pi)/(2.*np.pi)
    center=u.c.depth
    reach=u.inputs[:,1]
    top=np.interp(u.t,u.t[u.highs],raw[u.highs])
    preferred=.996*reach+.218
    rise=raw+wave(u.phase,.43,.122)*capped(preferred-top,.207)
    mark=wave(xm,-.006,.097)
    # Allow contact over an interval, then load and lift.
    guide=center+.018+1.347*xm*xm
    floor=np.maximum(.014,center)
    req=rise+(guide-rise)*mark
    u.contact=mark
    return floor+lifted(req-floor,.008)
def align_tool(a,u):
    c=u.c;fit=u.fit
    front=a.at(7);back=a.at(33)
    g0=fit.get('scale',.489)
    pl=front+u.get('lead')*g0
    pr=back+u.get('rear')*g0
    phi=direction(u)
    if fit.get('radius',0.):
        y=field.predict(u.supplied,u.phase,'stride')
        local=unit(V(y[:,0],.0,y[:,2]))
        u.radial=mv(ry(u.hip_yaw),local)
    pitch=u.get('slope')
    sep=c.spacing
    line=sweep(phi,pitch)
    target=.50*(pr+pl-sep*line)
    height=blade_height(a,u,target,pitch)
    lever=c.handle
    r=target.copy()
    P=mv(ry(phi),EX)
    r+=P*(fit.get('out',.044)*u.contact[:,None])
    # Leave space between the end of the handle and the waist during unloading.
    clear=fit.get('space',.0)
    if clear:
        side=mv(ry(u.hip_yaw-.695),EZ)
        shift=wave(u.phase,.414,.127)*clear
        r+=unit(side+EX*1.27)*shift[:,None]
    # The line from the upper hand to the lower one should remain clear
    # of the lead knee. Prefer the work side of the body over reaching across it.
    sleft=a.at(70)
    near=np.sum((sleft-r)*P,axis=1)
    u.knee_need=near
    maxr=fit.get('reach',.468)
    minr=fit.get('short',.228)
    from spade_contact import clear_cadence
    arm_balance=fit.get('fold',.0)
    if arm_balance:
        from spade_balance import desirable
        ideal=[desirable(u,33),desirable(u,7)]
    for j in range(10):
        pitch=np.arcsin(((r[:,1]-height)/lever).clip(-.773,.843))
        rod=sweep(phi,pitch)
        lead=r+rod*sep
        v=.0
        for k,(hand,top) in enumerate(zip((r,lead),(back,front))):
            d=hand-top
            gap=length(d)
            dif=lifted(gap-maxr,.008)-lifted(minr-gap,.013)
            if arm_balance:dif+=arm_balance*(gap-ideal[k])*(.18 if k==0 else fit.get('frontWeight',.18))
            v+=unit(d)*dif[:,None]
        w=length(sleft-(r+rod*np.clip(dot(sleft-r,rod),.0,sep+.13)[:,None]))
        # The ramp is active only while the tool is low.
        rise=smoother(.17-w,.0,.102)
        dist=dot(sleft-r,P)
        avoid=rise*lifted(.084+dist,.011)
        r-=.74*v
        r+=P*(.50*avoid[:,None])
        if fit.get('avoid',.0) and j%2==1:r+=.68*clear_cadence(a,u,r,rod)
        r=smooth(r,.023*HZ)
    if fit.get('extend',0.):
        from spade_contact import shoulder
        shoulder(a,u,r,rod)
        front=a.at(7);back=a.at(33)
    for k in range(int(fit.get('rounds',0))):
        tilt=np.arcsin(((r[:,1]-height)/lever).clip(-.823,.87))
        rod=sweep(phi,tilt)
        lead=r+rod*sep
        for hand,top in [(r,back),(lead,front)]:
            e=hand-top
            r-=.771*unit(e)*lifted(length(e)-fit.get('slack',.464),.004)[:,None]
        r=smooth(r,.019*HZ)
    r=smooth(r,.033*HZ)
    pitch=np.arcsin(((r[:,1]-height)/lever).clip(-.823,.87))
    base=ry(phi)@xyz(pitch+.5*np.pi,.0,.0)
    spin=fit.get('roll',.62)*(smoother(u.phase,.31,.463)-smoother(u.phase,.525,.664))
    spin*=np.tanh(c.discharge/22.)
    u.tool=Rigid(r,base@ry(spin))
    u.target_height=height
    u.blade=u.tool.point([.0,lever,.0])
    u.rear=r;u.front=u.tool.point([.0,sep,.0])
    u.shaft=u.tool.direction(EY)
    u.compensate=length(r-target)
    u.phi=phi;u.pitch=pitch;u.spin=spin
    a.look_at(u.blade,on=.469,vertical=41.,horizontal=48.,lead=.161,rate=197.,response=.139,name='铲头前方')
    if fit.get('cervical',0.):
        centre=blend(a.r[3],a.r[5],.505)
        a.r[4]=blend(a.r[4],centre,fit['cervical'])
def grasp(a,u):
    from spade_contact import select_arm,fit_hand
    for s,j,target,tag in [(-1,7,u.front,'front_limb'),(1,33,u.rear,'back_limb')]:
        normal=mv(ry(u.phi),-s*EX)
        if s>0 and u.c.grip=='cross':
            bar=u.tool.direction(EX)
            normal=-u.tool.direction(EZ)
        else:bar=u.shaft
        top=a.at(j);line=unit(target-top)
        hint=u.get(tag)
        hint=hint-dot(hint,line)[:,None]*line
        default=mv(ry(u.yaw),[s*.523,-.587,-.449])
        guide=unit(smooth(hint+.535*default,.055*HZ))
        if s>0 and u.c.grip=='straight':
            spin0=u.fit.get('guide',.0)
            if spin0:
                upright=unit(cross(line,bar))
                guide=unit(guide+spin0*upright)
                normal=unit(normal+u.fit.get('normal',.0)*unit(cross(line,bar)))
        u.arm=getattr(u,'arm',{})
        u.arm[s]=dict(bar=bar,normal=normal,guide=guide)
        fn=select_arm if u.fit.get('consistent',False) else fit_hand
        fn(a,u,s,bar,guide,normal,target)
