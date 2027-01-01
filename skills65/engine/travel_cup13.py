"""I8 | Moving handoffs. A planner supplies the route and prop geometry.
All body and object samples come from the motion generators.
"""
from keeper13 import *
from hold_axis13 import coupled_frame
from handoff_support13 import keep_support
from arm_full13 import occupied_hand
from meet_low13 import later,predict

def narrow(q):
    # Very small heading changes belong to ordinary gait. Respect the
    # same continuous turn centre and speed profile used for a corner.
    if not q.angle or abs(q.angle)>=9.:return q
    t,w,angle=q.turn_at,q.duration,q.angle
    if abs(.5*w)>min(t,q.seconds-t)or not .31<w<4.1:
        raise ValueError('turn lies outside the moving route')
    if q.angles or q.speeds:raise ValueError('use one formulation for the route')
    shape=((t-.5*w,0.),(t-.31*w,.106*angle),(t,.5*angle),
           (t+.31*w,.894*angle),(t+.5*w,angle))
    pace=((max(.0,t-.70*w),q.speed),(t-.048*w,q.apex or q.speed),
          (min(q.seconds,t+.65*w),q.exit or q.speed))
    return replace(q,angle=.0,angles=shape,speeds=pace)

def time_reach(a,g):
    place_contact(a,g)
    if g.outer:return
    if g.place:
        # A low surface wants the hand closer to the shoulder line on
        # release. Project the next fraction of the same unedited step.
        side=ease(g.width,.367,.602)
        weight=g.depth*(.55+.45*side)
        delay=(.11+.038*g.low)*weight/np.maximum(1.07,g.speed)
        n=min(len(a.t)-1,int(round((g.t+delay)*a.hz)))
        if n!=g.i:
            g.i=n;g.t=float(a.t[n]);g.dt=a.t-g.t
            g.lead=float(dot(g.point-a.path[n],a.axes[n,:,2]))
            schedule_goal(a,g)
    elif g.p.notice>=.0:
        # A late request can still be caught by an arm already reaching
        # forward. Pass by if only a snap could reach the object in time.
        j=wrist(g.s)
        now=int(np.clip(round(g.p.notice*a.hz),0,len(a.t)-1))
        gap=length(a.body[j][now]-g.point)
        cost=lin(gap,.327,1.435)
        plan=.228+.113*cost+.068*g.depth+.024*g.high
        if g.t-g.p.notice<plan:
            g.late=True
            g.outer=True
            schedule_goal(a,g)
            g.late=True

def guide_body(base,jobs):
    guess=forecast(base,jobs,time_reach)
    # Solve a second time only if the inclined shoulder actually
    # benefits from a different instant during the same footstep.
    def point(g):return tuple(float(v)for v in g.point)
    cues={}
    for task in guess.trips:
        g=task.incoming
        if not usable(g) or g.abort or g.depth<.163 or g.speed>2.586:continue
        k=predict(guess,g,guess)
        if k>g.i and (task.outgoing is None or task.outgoing.t-guess.t[k]>.778):
            cues[point(g)]=k
    if not cues:return guess
    def refined(a,g):
        time_reach(a,g)
        if not g.place and not g.outer and point(g)in cues:later(a,g,cues[point(g)])
    return forecast(base,jobs,refined)

def ease_hand(a,f,net):
    info=grip_trajectory(a,f,net,track=skim)
    f.command=info
    if info is None:return
    d=f.outgoing
    pace=max(f.incoming.speed,d.speed if usable(d)else .0)
    after_touch(a,f,info,True)
    prepare_swing(a,f,info)
    # A moving shoulder at mid-run benefits from a little more lead.
    soft=.014+.043*ease(pace,2.071,4.167)
    return apply_arm(a,f,info,soft)
ease_hand.prepare=guide_body
ease_hand.loaded=occupied_hand

def confirm(base,jobs,net):
    return resolve_jobs(base,jobs,net,ease_hand)
def on_decision(old,new,at):
    live=[f.incoming for f in new.trips if f.item.notice==at and usable(f.incoming)]
    fade=.233
    if live:
        fade=np.clip(min(g.t-at for g in live)*.93,.216,.294)
    coupled_frame(old,new,at,fade)
    return keep_support(update_path(old,new,at,fade),at,fade)
def handoff(a,f,net):
    return ease_hand(a,f,net)
handoff.resolve=confirm
handoff.switch=on_decision

def distribute(q,debug=False,*,models=None):
    q=Errand(**q)if isinstance(q,dict)else q
    return show_delivery(narrow(q),debug,models=models,driver=handoff)
