"""Task range selection at jogging speed. Reserve a low reach for when
the wrist is actually alongside the object. The body follows the path
throughout. Keep enough motion for the next step even after a cancellation."""
from inclined13 import *
@dataclass
class SideCatch(ReleaseStride):
    return_body:float=1.
    unwind:float=.942
    spare_reach:float=.851
    leg_share:float=.963
    borrow:float=.792
    release_head:float=.829
    late_reach:float=.831
    descend:float=.717
    open_elbow:float=.631
    def check(self):
        super().check()
        if any(not .0<=k<=1. for k in (self.late_reach,self.descend,self.open_elbow)):
            raise ValueError('Late reach and sweep must be fractions')
        return self
def meet_near(a,g):
    time_reach(a,g)
    if not usable(g)or g.place:return
    p=a.p
    low=ease(g.depth,.072,.65)
    high=ease(g.speed,1.75,3.196)
    use=low*high*p.late_reach
    if use<=1.e-4:return
    # The movement hint supplied by the caller is a table position,
    # not a mandatory catch time. Consider local stride and shoulder angle.
    delta=g.point-a.path
    ahead=dot(delta,a.axes[:,:,2])
    w=dot(delta,a.axes[:,:,0])*g.s
    shoulder=a.body[wrist(g.s)-2]
    ang=a.t-g.t
    length0=length(g.point-shoulder)
    floor=np.minimum(.109,.083+.052*(1.-g.run))
    desired=mix(g.lead,max(floor,.139+.018*ease(g.width,.451,.595)),use)
    span=np.clip(.191/max(1.031,g.speed),.035,.129)
    select=(ang>=-.00001)&(ang<=span)&(ahead>.048)
    if not np.any(select):return
    distance=length0-np.min(length0[select])
    cost=(ahead-desired)**2+.49*use*distance**2+.13*use*(w-g.width)**2
    i=int(np.argmin(np.where(select,cost,np.inf)))
    later(a,g,i)
def arc_planner(base,jobs):
    # The ordinary forecaster already accounts for a low walking table.
    if not base.p.late_reach:return guide_body(base,jobs)
    a=guide_body(base,jobs)
    use={tuple(g.point)for g in a.goals if usable(g)and not g.place and g.depth>.072 and g.speed>1.75}
    if not use:return a
    prev={(tuple(g.point),g.place):g.i for g in a.goals}
    def adjust(r,g):
        if not g.place and tuple(g.point)in use:
            meet_near(r,g)
        else:
            time_reach(r,g)
        index0=prev.get((tuple(g.point),g.place),g.i)
        if index0>g.i and not g.outer:later(r,g,index0)
    return forecast(base,jobs,adjust)
def follow_arc(a,f,g,center):
    m=flowing_goal(a,f,g,center)
    q=a.p
    if not usable(g)or g.place:return m
    v=ease(g.speed,1.774,3.184)
    need=ease(g.depth,.083,.812)
    if need*v<1.e-4:return m
    # A fast hand can cross a table diagonally. It needn't descend
    # to the shelf's height a metre before it gets there.
    t=-g.dt
    prior=g.attack
    flex=smoother(t,.016,.355)*(1.-smoother(t,prior,prior+.201))
    up=(.083+.106*g.depth+.033*g.low)*q.descend
    shift=(.032+.036*g.depth)*q.open_elbow
    vector=up*EY-shift*(.623*g.s*a.axes[:,:,0]+.744*a.axes[:,:,2])
    m.goal+=v*need*flex[:,None]*vector
    return m
def active_reach(a,f,net):
    info=grip_trajectory(a,f,net,track=follow_arc)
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
    fair_arm(a,f,f.incoming,a.p.ease_in)
    if f.outgoing:fair_arm(a,f,f.outgoing,a.p.ease_out)
    return info
def stage_arc(a,jobs):return line_of_travel(a,jobs,arc_planner)
active_reach.prepare=stage_arc
active_reach.loaded=occupied_hand
def assignments(base,jobs,net):return resolve_jobs(base,jobs,net,active_reach)
def carry_swing(a,f,net):return active_reach(a,f,net)
carry_swing.resolve=assignments
carry_swing.switch=recover_later
def change_route(q,debug=False,*,models=None):
    return delivery(q,debug,models=models,driver=carry_swing)
def move_along(p,debug=False,*,models=None):
    q=SideCatch(**p)if isinstance(p,dict)else p
    return release_in_stride(q,debug,models=models,route=change_route)
