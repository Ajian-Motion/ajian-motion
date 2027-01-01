"""Look at the route, let the shoulders and arms anticipate the height,
and carry attention ahead before the trailing foot has finished."""
from beam_knee13 import *
from feet12 import bend_chain
from phase12 import limit
from arm_margin13 import reserve
@dataclass
class WatchStep(RoomStep):
    upper:float=.724
    effort:float=1.164
    schedule:float=.949
    gaze:float=.861
    shoulder:float=.718
    def check(self):
        super().check()
        if not 0.<=self.gaze<=1. or not 0.<=self.shoulder<=1.:raise ValueError('response and gaze must be fractions')
        return self
def shift_trunk(x,a):
    q=a.q;t=a.t;h=q.hz
    if not (q.upper or q.gaze or q.shoulder):return x
    p,r=fk(x)
    front=a.foot[0];rear=a.foot[1]
    start=front.t0;finish=rear.t1
    span=rear.at-front.at
    if span<.086:raise ValueError('Unclear step order')
    forward=ry(a.mover.h[a.mover.window]);back=tr(forward)
    lead=1. if front.j==85 else -1.
    u=(t-front.at)/span
    threshold=ease(q.high,.033,.248)
    width=ease(q.width,.052,.246)
    load=.21+.66*threshold+.13*width
    early=smoother(t,start-.667,start-.085)*(1.-smoother(t,front.at-.19,rear.at+.183))
    body=smoother(t,start-.41,start+.209)*(1.-smoother(t,rear.at-.162,finish+.272))
    active=smoother(t,start-.281,start+.183)*(1.-smoother(t,rear.at+.011,finish+.347))
    target=read_posture(a.field.trunk,u)if a.field is not None else None
    chest=(p[7]+p[33])*.5
    spine=mv(back,unit(chest-p[1]))
    theta=np.arctan2(spine[:,2],spine[:,1])
    # Forward tilt during a single higher step is transient. Keep the
    # incoming run lean and apply only as much as remains on this step.
    if target is not None:
        want=.47*np.clip(target[:,0],.076,.276)+.53*(.092+.149*load)
        swing=target[:,3]*lead
        sideways=target[:,1]*lead
    else:
        want=.119+.087*load
        swing=lead*np.cos((u-.38)*2.72)*.129
        sideways=-lead*.032
    push=smooth(np.clip(want-theta,.007,.207),.073*h)
    lean=q.upper*body*(push+.019*load)
    # Heading of the thorax remains relative to the locomotor curve.
    yaw0=atan_h(mv(back,p[33]-p[7]))
    rotate=limit(wrap(swing-yaw0),-.131,.131,.019)
    yaw_shift=active*q.upper*smooth(rotate,.079*h)*.489
    crossing=np.tanh((u-.335)*3.1)
    lean_side=active*q.upper*smooth(np.clip(.48*sideways+.034*lead*crossing,-.067,.067),h*.082)
    def rotate_axes(rx,ry_,rz):return forward@xyz(rx,ry_,rz)@back
    for j,f in [(2,.419),(3,.581)]:
        turn=rotate_axes(lean*f,yaw_shift*f,-lean_side*f)
        set_world_parent(r,j,turn@r[j])
    # Aim at the next two steps rather than trying to turn the face all
    # the way down to an object no longer visible under the chin.
    normal=mv(r[5],EZ)
    down=np.arcsin(np.clip(-normal[:,1],-1.,1.))
    nod=smooth(np.clip(.193+.267*load-down,-.02,.416),.143*h)*q.gaze*early
    # As the front leg takes weight, let the gaze return to the path
    # before the body has fully risen.
    stabilise=(1.-early)*lean*.69
    for j,f in [(4,.462),(5,.538)]:
        turn=rotate_axes((nod-stabilise)*f,-.45*yaw_shift*f,.48*lean_side*f)
        set_world_parent(r,j,turn@r[j])
    trunk_pose=from_world(x[:,:3],r)
    # Match the wrist direction and elbow fold gently to the learned
    # rise response. Keep the wrist and fingers in their own local axes.
    if q.shoulder:
        pos,rot=fk(trunk_pose)
        for s,j in ((-1,7),(1,33)):
            side=s*lead
            old=pos[j+2]-pos[j];upper=pos[j+1]-pos[j]
            arm=mv(back,old)
            if target is not None:
                off=6 if side>0 else 10
                fore=target[:,off:off+3]*[s,1.,1.]
            else:
                fore=arm+V(.043*s,.047,0.)
            offset=fore-arm
            addx=s*load*(.048+.046*(.5-.5*crossing*side))
            dx=np.clip(.29*offset[:,0]+addx,-.128,.128)
            dy=np.clip(.49*offset[:,1]+.033*load,-.042,.142)
            dz=np.clip(.477*offset[:,2],-.122,.112)
            delta=smooth(V(dx,dy,dz),.083*h)
            cue=active*q.shoulder*(.651+.349*load)
            new=old+mv(forward,delta)*cue[:,None]
            pole=upper-old*(dot(upper,old)/np.maximum(dot(old,old),.003))[:,None]
            guided=mv(align(old,new),pole)
            elbow,hand=bend_chain(pos[j],pos[j]+new,unit(guided),length(L[j+1]),length(L[j+2]))
            r[j]=align(upper,elbow-pos[j])@rot[j]
            r[j+1]=align(old-upper,hand-elbow)@rot[j+1]
    out=fixq(from_world(x[:,:3],r))
    for j in ids:
        if j not in (2,3,4,5,7,8,33,34):
            k=3+4*index[j];out[:,k:k+4]=x[:,k:k+4]
    out=reserve(out,t,active,.093)
    out[(body+active+early)<1e-8]=x[(body+active+early)<1e-8]
    a.eyes=NS(count=early,lean=lean,nod=nod)
    return fixq(out)
def traverse(cfg,debug=False,model=None):
    q=WatchStep(**cfg)if isinstance(cfg,dict)else cfg
    x,a=body_plan(q.check())
    x=reshape(x,a,model)
    x=centered(x,a)
    x=shift_trunk(x,a)
    x=finish_step(x,a)
    return (x,a)if debug else x
