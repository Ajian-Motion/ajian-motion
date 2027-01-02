"""Ground support from the observed asymmetric timing of two-foot strokes."""
from spade import *
from am import feet12
from pressure_feet import vertical_limit
def locate(u):
    c=u.c;get=u.get
    # Stance inferred around the low phase rather than the crossing feet.
    v=np.median(get('foot')[u.lows],axis=0)*LEG
    # Separate lightly opened side stance from work with a progression.
    stride=u.fit.get('span',1.)
    width=c.width or np.clip(-v[0]+.075,.187,.32)
    front=np.clip(v[2]*.873*stride,.319,.668)
    if c.advance>0.:
        front=min(front,.49+.06*(1.-min(1.,c.advance/.56)))
        width=max(width,.253)
    if c.transition=='unload':
        from spade_unload import prepare
        width,front=prepare(u,width,front)
    u.base=np.array([-width,.0,front])
    u.feet=[]
    moving=c.advance>.005 and c.cycles>1
    for i,s in enumerate([-1,1]):
        lead=i==0
        ray=get('lead_foot'if lead else'rear_foot')
        yaw=np.arctan2(ray[:,0],ray[:,2])
        nominal=np.median(yaw[u.lows])
        yaw=np.clip(nominal+(0.067 if lead else -.11),.0 if lead else .492,.715 if lead else 1.483)
        h=yaw+np.zeros(u.n)
        foot=-.5*s*u.base
        dirH=mv(ry(h),EZ)
        time=u.timing[:,1+6*i:7+6*i]
        start_t,mid_t,end_t,centre,loft,angle0=time.T
        r=np.zeros(u.n)
        air=np.zeros(u.n)
        roll=np.zeros(u.n)
        out=np.zeros(u.n)
        if moving:
            # Rear foot goes first. Both feet are never dragged together.
            # Anchor stride lengths, allow a short toe-off and heel arrival.
            width0=(.24 if lead else .211)+.112*c.advance
            mid=np.clip(.7*centre+.3*mid_t,.65 if lead else .48,.812 if lead else .659)
            dt=u.inputs[:,3]
            r0=width0/np.maximum(dt,3.)
            r0=np.minimum(r0,.093)
            for k in range(c.cycles-1):
                progress=np.clip((u.u-k-mid)/(2.*r0)+.5,.0,1.)
                r+=smoother(progress,.0,1.)
                pulse=np.sin(np.pi*progress)**2
                air+=pulse*np.clip(loft*(1.31 if lead else 1.56),.021,.068)
                out+=pulse*(.028 if lead else .035)
                roll+=pulse*(.124-.457*progress if not lead else .445-.818*progress)
        if not lead and moving and c.transition=='unload':
            from spade_unload import release
            roll,air,r=release(u,h,roll,air,r)
        if moving and c.transition=='unload' and u.fit.get('landing',.0):
            from spade_unload import clearance
            air=clearance(c,r,air,u.fit.get('landing',1.))
        pad,offset=feet12.rocker(roll,.521*roll)
        pos=foot+V(s*out,.0,c.advance*r)
        ank=pos+V(.0,pad+air,.0)+dirH*offset[:,None]
        u.feet.append(dict(s=s,flat=pos,ank=ank,p=roll,toe=.521*roll,yaw=h,prog=r,air=air))
    u.midpoint=(u.feet[0]['flat']+u.feet[1]['flat'])*.5
    u.motion=np.linspace(.0,.0,u.n)
    if moving:
        # The mass travels through double support before and after each
        # step. Smooth only this path; sole locations remain independent.
        u.motion=smooth(u.midpoint[:,2],.211*HZ)
def legs(a,u):
    if u.c.transition=='unload':
        from spade_unload import transfer
        transfer(u,a)
    shift,ratio=vertical_limit(u,a,u.feet)
    u.sink=shift;u.limit=ratio
    a.root[:,1]-=shift
    for i,foot in enumerate(u.feet):
        j=69+14*i
        s=foot['s']
        direction=unit(u.get('lead_thigh'if i==0 else 'rear_thigh'))
        angle0=foot['yaw']+s*.018
        pole=mv(ry(angle0),EZ)
        # The learned pre-flexion gives the sagittal direction. Keep the
        # pole in the same hemisphere as the planted sole to prevent flips.
        start=a.at(j)
        axis=unit(foot['ank']-start)
        bend=direction-dot(axis,direction)[:,None]*axis
        ray=unit(pole-dot(axis,pole)[:,None]*axis)
        w=.55*smoother(length(bend),.095,.33)*smoother(dot(unit(bend),ray),.38,.877)
        actual=unit(smooth(ray+(unit(bend)-ray)*w[:,None],.082*HZ))
        foot['pole']=angle0-a.heading;foot['custom_pole']=actual
    feet12.solve_legs(Record(h=a.heading,root=a.root),u.feet,a.r)
