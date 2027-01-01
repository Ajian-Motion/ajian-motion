"""Choose the reach from the moving shoulder, and share the work among
lower back, upper back and shoulder girdle. The path is not re-timed.
"""
from relative_hand13 import *
from pickup_field12 import pick_curves,reach_parameters
from shelf_field12 import shelf_curve

def place_contact(a,g):
    if g.outer:return
    s=g.s
    shoulder=a.body[wrist(s)-2]
    h=g.h
    origin=a.axes
    # For a low pickup the working shoulder has already moved forward
    # by the time the hand goes out. Forecast that movement before
    # choosing a point alongside the table.
    angle0=np.clip(g.width/.716,.27,.94)
    near=1.-ease(g.width,.419,.65)
    field=pick_curves(np.array([-.421,.0,.211]),h,float(angle0),near,g.run)
    shelf=shelf_curve(np.array([-.441,.0,.331]),h,1.,g.place)
    shift=np.clip(field['chestZ'][1],-.02,.178)
    add=.072*g.depth+.171*g.low+.653*shift
    high=.026+.078*g.high-.021*(1.-g.run)
    lead=(.153+.068*g.run+.021*g.place+high+add)
    # Penalise going behind the working hip during a direction change.
    relative=mv(tr(origin),g.point-shoulder)
    distance=dot(g.point-a.path,origin[:,:,2])
    rel=dot(g.point-a.path,origin[:,:,0])*s
    aim=np.square((relative[:,2]-lead)/.13)
    aim+=.338*np.square((rel-g.width)/.158)
    aim+=.46*np.square((a.t-a.t[g.near])/(.411+.071*g.depth))
    aim+=1.9*np.square(np.minimum(distance-.104,.0)/.065)
    aim+=np.maximum(abs(a.t-a.t[g.near])-(.47+.19*g.low),.0)*31.
    corrected=int(np.argmin(aim))
    factor=.656+.344*g.depth
    g0=int(round((1.-factor)*g.i+factor*corrected))
    g.i=int(np.clip(g0,0,len(a.t)-1))
    g.t=float(a.t[g.i]);g.dt=a.t-g.t;g.lead=float(distance[g.i])
    tag=reach_parameters(h,float(angle0),near,g.run)
    # Open-arm timing uses the family model, with a smaller influence
    # during a near-sprint. Keep a separate withdrawal for placement.
    g.attack+=np.clip(float(tag['reach'])-.455,-.096,.123)*(.411-.116*g.run)
    g.attack+=.026*g.depth
    g.leave+=.036*g.depth
    g.desired=NS(lean=field['lean'][1],roll=field['roll'][1],chest=shift,shelf=shelf['roll'][1])
    if g.t<.226 or g.t>a.t[-1]-.143:g.outer=True
    schedule_goal(a,g)

def chest(a,g,strength=1.):
    s=g.s;u=g.dt;h=a.hz
    # Take the lateral roll and forward bend of a deliberate reach as
    # soft preferences. Preserve counter-swing of the opposite arm.
    wish=.635*g.depth+.327*g.low
    fall=-s*np.clip(.213*abs(g.desired.roll)+.106*wish,.0,.197)
    slope=-.143*wish+.094*np.clip(g.desired.lean,-.1,.26)
    before=smoother(u,-g.attack-.163,-.125)
    load=before*(1.-smoother(u,.09,g.leave+.09))*g.live
    hold=load*strength
    attitude=a.axes@expv(V(slope*hold,s*(.063-.037*g.high)*hold,fall*hold))@tr(a.axes)
    for j,amount in [(2,.87),(3,1.),(6,.844),(32,.844)]:
        a.r[j]=blend(ID+np.zeros_like(attitude),attitude,amount)@a.r[j]
    # Damped task-space reach allocation. Use offsets from the whole
    # surrounding arc to limit a one-frame response as a foot comes up.
    sign=6 if s<0 else 32
    root=a.root
    focus=np.exp(-(u/(.102-.046*g.run))**2)
    if focus.sum()<=0:return
    target=g.point
    j=sign+1
    source=estimate(root,a.r,j)
    dist=length(target-source)
    residual=dist[g.i]-.441-.021*g.run
    a0=hold[:,None]
    share=smoother(u,-g.attack-.107,-.18)*(1.-smoother(u,.117,g.leave+.025))
    for phase in range(3):
        points={k:estimate(root,a.r,k)for k in (2,3,j)}
        curr=points[j][g.i];wrist_direction=unit(target-curr)
        gap=length(target-curr)-(.437+.014*g.run+.021*g.low)
        if gap<.003:break
        pivot=points[2][g.i]
        lever=cross(curr-pivot,wrist_direction)
        delta=lever*gap/(.025+dot(lever,lever))
        relative=mv(tr(a.axes[g.i]),delta)
        relative=np.clip(relative,[-.083,-.071,-.089],[.083,.071,.089])
        for k,w in [(2,1.),(3,.935),(sign,.756),(38-sign,.692)]:
            amount=w*share*strength*g.live
            g0=a.axes@expv(relative*amount[:,None])@tr(a.axes)
            a.r[k]=g0@a.r[k]
    g.need=residual
    g.after=length(estimate(root,a.r,j)[g.i]-target)

def limit_view(a):
    # Express the turn of the head relative to the ribcage. Fade only
    # the excess, so the head can still aim at the placement ahead.
    for j,limit0 in [(4,.681),(5,1.045)]:
        rp=a.r[3];body=a.r[j]
        orig=a.pre[j]
        current=blend(orig,body,a.p.attention)
        delta=rotvec(tr(rp)@current)
        size=length(delta)
        bounded=limit(size,0.,limit0,.076)
        trim=1.-np.minimum(1.,bounded/np.maximum(.00001,size))
        trim*=smoother(size,limit0-.266,limit0+.022)
        a.r[j]=rp@expv(delta*(1.-trim)[:,None])

def forecast(a0,pieces,planner=place_contact):
    a=copy(a0)
    a.pre=a0.pre.copy();a.r=a0.pre.copy();a.root=a0.base[:,:3].copy()
    a.objects=[];a.events=list(a.cues)
    a.trips,a.goals=requests(a,pieces,planner)
    low_step(a);anchor_torso(a);raising(a)
    for g in a.goals:
        if usable(g):chest(a,g)
    aim_pass(a);limit_view(a);opposite(a)
    return a
def relay(a,f,net):
    return keep_joint(a,f,net)
relay.prepare=forecast
def intercept_motion(q,debug=False,*,models=None):
    return show_delivery(q,debug,models=models,driver=relay)
