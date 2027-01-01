"""Anticipate the destination through a running jump.
A first landing that can load the outside leg permits an earlier turn.
"""
from crest13 import *
from phase12 import interpolate
from kin12 import set_world_parent,atan_h,tr

def route(p,q,follow=1.):
    side=-1. if q.left else 1.
    theta=q.departure*side
    power=ease(abs(theta),.5,29.)
    outside=ease(theta,-9.,9.)
    # The second foot can accept a change of direction on the inside
    # landing. Keep the air path straight, turn after taking weight.
    earlier=.035+.036*ease(q.drop,.213,.96)
    later=earlier+.169
    start=mix(.332,mix(later,earlier,outside),follow*power)
    end=min(q.after-.127,.706+.0033*abs(theta)+.043*(q.speed-3.15)+.101*(1.-outside))
    end=mix(p.depart_keys[0][-1][0],max(.641,end),follow*power)
    span=end-start
    angles=tuple((float(start+k*span),float(theta*y))for k,y in
                 [(0.,0.),(.119,.055),(.344,.333),(.728,.846),(1.,1.)])
    p.depart_keys=(angles,p.depart_keys[1])
    p.early=outside;p.plan=follow*power
def look_through(a,q):
    """Apply the residual heading to one world-space upper body. Let
    both feet keep their own pressure points, even on a diagonal exit."""
    t=a.t-a.d;dt=a.dt;r=a.r;p=a.p;hz=p.hz
    strength=p.plan
    if not strength:return
    end=p.depart_keys[0]
    theta=end[-1][1]*RAD
    outgoing=interpolate(t,end,.0)*RAD
    h=smooth(outgoing,.074*hz)
    jump_time=a.t
    lead=.11+.115*p.early
    def forward(amount):return np.interp(t+amount,t,h)
    # The scheduled stride already carries the body under the pressure
    # point. Restore lateral path in the task's constraint interval.
    radial=integrate(V(np.sin(outgoing),0.*h,np.cos(outgoing)-1.)*p.exit_speed,a.t)
    radial-=radial[a.j].copy()
    handoff=1.-smoother(a.t,a.hit+.027,a.hit+.221)
    a.root[:,0]+=(radial[:,0]-.72*radial[a.j,0])*handoff
    a.root[:,2]+=.362*radial[:,2]*handoff
    window=smoother(t,-.375,-.094)*(1.-smoother(t,.252,.681))
    look=smoother(t,-.289+.171*(1.-p.early),.115+.171*(1.-p.early))
    look*=1.-smoother(t,.202,.517)
    anticipation=theta*look*(.151+.099*p.early)
    eye=.602*(forward(lead)-h)+anticipation
    shoulder=.482*(forward(.69*lead)-h)+.418*anticipation
    hip=.226*(forward(.094)-h)+.274*anticipation
    lean=limit(np.gradient(h,t)*p.exit_speed*.032,-.162,.162,.021)
    w=.066*np.sin(np.clip(t/.42,0.,1.)*np.pi)*theta
    eye=limit(eye,-.518,.518,.018)
    shoulder=limit(shoulder,-.28,.28,.017)
    for j in (1,2,3,4,5,6,32,7,33):
        if j==1:
            lock=1.-smoother(t,.048,.291)
            follow=hip
            tilt=-.374*lean
        elif j in (4,5):
            lock=1.-smoother(t,.07,.389)
            follow=eye if j==5 else .716*eye+.167*shoulder
            tilt=-.286*lean
        else:
            lock=1.-smoother(t,.138,.48)
            follow=shoulder*(.647 if j==2 or j in (7,33)else 1.)
            tilt=-lean*(.713 if j in (3,2)else .481)
        around=h*lock+follow*window
        rotate=ry(around)@xyz(0.,.0,tilt*window)
        if j in (7,33):
            # Apply the shoulder correction once, including every finger.
            set_world_parent(r,j,rotate@r[j])
        else:r[j]=rotate@r[j]
    a.facing_out=h
    a.head_cue=eye
def bearing(a,feet):
    if not hasattr(a,'facing_out'):return
    h=a.facing_out
    dt=a.t-a.d
    # The standard stride stores the shoe yaw in world space but its
    # knee hint relative to the path. Bring the latter into the same frame.
    for f in feet:
        pre=1.-smoother(a.t,-.372,-.074)
        h0=interpolate(a.t,a.p.approach_keys[0],.0)*RAD
        pivot=f['s']<0
        arrival=(1.-smoother(dt,.121,.238))if pivot else (1.-smoother(dt,.17,.331))
        knee=h*(1.-.128*arrival)
        f['pole']+=knee+h0*pre
        if pivot:
            # Pose the foot toward the turn before meeting the ground.
            # Keep the change small, and remove it before the leg releases.
            turn=a.p.depart_keys[0][-1][1]*RAD
            target=turn*(.073+.043*a.p.early)*a.p.plan
            w=smoother(dt,-.162,-.028)*(1.-smoother(dt,.114,.34))
            f['pole']+=target*w
            f['yaw']+=target*w

def jump_route(q,preview=1.,adapt=True):
    p,light=flight_plan(q)
    p.closed()
    if preview:route(p,q,preview)
    else:p.plan=.0
    a=design(p)
    a.light=light
    if adapt:bound_motion(a,q,light)
    else:assign_motion(a,q,light)
    pelvis(a)
    thorax(a)
    look_through(a,q)
    feet=[transfer_leg(a,s)for s in(-1,1)]
    bearing(a,feet)
    h=(-1. if q.left else 1.)*q.angle*RAD
    beam=lambda x:x[...,2]*np.cos(h)-x[...,0]*np.sin(h)
    if q.kind=='gap':
        full=beam(a.target-a.origin)
        pad=np.clip((full-q.width-.26)*.48,.045,.559)
        z0=beam(a.origin)+.184+pad
    else:
        if adapt:z0=fit_lip(a,q,feet,h)
        else:z0=a.dist*.524*np.cos(h)-.5*q.width
        avoid_bar(a,q,feet,z0,h)
    protect(a,feet)
    x,a=join_runner(a)
    x=rebase(x,a,q,z0)
    if not np.isfinite(x).all():raise ValueError('invalid jump trajectory')
    return x,a

def cross_free(config,debug=False):
    q=Over(**config)if isinstance(config,dict)else config
    q.check()
    x,a=jump_route(q)
    if q.run_up:
        velocity=q.speed*np.cos((q.approach+q.angle)*RAD)
        if velocity<.79:raise ValueError('approach close to parallel with edge')
        best=abs(q.run_up+x[0,2])
        for _ in range(4):
            error=q.run_up+x[0,2]
            before=np.clip(a.onset+error/velocity,1.18,18.94)
            if best<.56*velocity/q.hz+.006 or abs(before-a.onset)<.46/q.hz:break
            y,b=jump_route(replace(q,before=before))
            check=abs(y[0,2]+q.run_up)
            if check>=best:break
            best=check;x,a=y,b
        if best>.79*q.speed/q.hz+.035:raise ValueError('cannot meet run-up distance')
        if q.kind=='gap':
            residual=x[0,2]+q.run_up
            x[:,2]-=residual
            a.offset+=residual
            a.scene=a.stage=full_stage(q,x)
    a.run_up=-x[0,2]
    return (x,a)if debug else x
