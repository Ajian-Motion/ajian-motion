"""The turn of the shoulder, an unoccupied swing and the kind of object
constrain how the carrying arm responds. Correct only the future of a
released arm when the target changes. Do not change the gait time line."""
from free_arm13 import *
@dataclass
class ErrandArc(Passing):
    settle:float=.974
    resume:float=.59
    momentum:float=.868
    arrival:float=.75
    passage:float=.68
    fingers:float=.667
    tempo:float=.7
    bring:float=.773
    carry:float=.779
    def check(self):
        super().check()
        if any(not .0<=q<=1. for q in (self.arrival,self.passage,self.fingers,self.tempo,self.bring,self.carry)):
            raise ValueError('Adjustment strengths are fractions')
        return self
def flowing_goal(a,f,g,center):
    # Use the existing hand target and replace part of the motion along
    # the path during transfer. Reserve enough elbow to let go.
    v=skim(a,f,g,center)
    b=a.p
    run=ease(g.speed,1.64,3.1)
    if not run or not b.passage:return v
    u=g.dt
    basis=a.axes
    ref=g.point
    relative=mv(tr(basis),ref-v.goal)
    # A wider world-space intercept slows the wrist near the object,
    # even when the player's body is running past it.
    speed=run*(1.-.317*ease(g.speed,3.36,4.43))*b.passage
    if g.place:speed*=.68
    band=np.where(u<.0,.167,.195)
    focus=(1.-smoother(abs(u),.036,band))
    bias=relative[:,2]*speed*focus
    # Keep prep from being pulled ahead too much when the shoulder
    # cannot shorten the forearm any more.
    q=.018+.032*b.bring
    delta=q*np.tanh(bias/q)
    v.goal+=basis[:,:,2]*delta[:,None]
    return v
def bring_arm(a,f,info):
    b=a.p
    g=f.incoming;d=f.outgoing
    h=a.hz
    weight=smoother(g.speed,1.471,3.205)
    if b.arrival*weight>.00001:
        # An arm can leave its old swing gradually before a quick grip.
        # Offset the lead according to free-hand speed, without
        # lengthening the plant or hand-off.
        lead=b.arrival*weight*(.089+.069*b.tempo)
        a0=smoother(g.dt,-g.attack-.179-lead,-.099+.041*b.tempo)
        arrival=a0*g.live
        if usable(d):arrival*=1.-smoother(d.dt,.117,d.leave+.233)
        active=b.arrival*weight*smoother(-g.dt,.016,.213)
        info.flex=mix(info.flex,arrival,active)
    if b.fingers>.0 and weight>.001:
        close=smoother(g.dt,-.118+.037*g.run,.067-.023*g.run)
        if usable(d):close*=1.-smoother(d.dt,-.039,.116-.024*d.run)
        info.close=mix(info.close,close*g.live,b.fingers*weight)
def dynamic_hold(a,f):
    p=a.p;r=a.r;g=f.incoming
    if g.abort or p.carry<=.001:return
    k=f.command;w=k.hand
    vessel=f.item.vessel
    moving=smoother(g.dt,.189,g.leave+.248)
    if usable(f.outgoing):
        d=f.outgoing
        moving*=smoother(-d.dt,.18,d.attack+.244)
    if moving.max()<.001:return
    pace=ease(a.v,1.452,3.452)
    power=(1.-.19*pace)*p.carry*moving
    # Extract the local fore-aft excursion of this elbow from the same
    # unladen stride, relative to the corresponding shoulder.
    trot=mv(tr(a.axes),a.body[w-1]-a.body[w-2])
    fore=trot[:,2]
    bias=smooth(fore,.044*a.hz)-smooth(fore,.361*a.hz)
    speed=np.gradient(smooth(bias,.071*a.hz),a.t)
    lateral=trot[:,0]
    salt=smooth(lateral,a.hz*.059)-smooth(lateral,a.hz*.427)
    direction=tr(a.axes)
    # Keep a glass steady and allow more swing for a light solid.
    route=bias-.027*speed
    bend=np.tanh(route/.218)
    roll=np.tanh(.547*salt/.071)
    amount=power*(.572 if vessel else 1.)
    action=-amount*bend*(.149+.328*(1.-pace))
    lower=amount*(.064*bend+.037*np.tanh(speed))
    rotation0=a.axes@xyz(action,.0,amount*.057*roll)@direction
    rotation1=a.axes@xyz(lower,.0,amount*.043*roll)@direction
    r[w-2]=rotation0@r[w-2]
    r[w-1]=rotation1@r[w-1]
    for j in range(w,w+16):r[j]=rotation1@r[j]
def approach(a,f,net):
    info=grip_trajectory(a,f,net,track=flowing_goal)
    f.command=info
    if info is None:return
    d=f.outgoing
    pace=max(f.incoming.speed,d.speed if usable(d)else .0)
    after_touch(a,f,info,True)
    prepare_swing(a,f,info)
    bring_arm(a,f,info)
    soft=.014+.043*ease(pace,2.071,4.167)
    apply_arm(a,f,info,soft)
    dynamic_hold(a,f)
    return info
approach.prepare=guide_body
approach.loaded=occupied_hand
def choose(base,jobs,net):return resolve_jobs(base,jobs,net,approach)
def travel_arm(a,f,net):return approach(a,f,net)
travel_arm.resolve=choose
travel_arm.switch=revise
def actual(p,debug=False,*,models=None):
    q=ErrandArc(**p)if isinstance(p,dict)else p
    return delivery(q,debug,models=models,driver=travel_arm)
