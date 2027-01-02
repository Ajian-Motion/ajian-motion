"""Original 13.3 C takes. Keep the contact timelines at their native 60 Hz."""
import numpy as np
from assembly import Stage, box
from control import Actor
from kin12 import (ID, EX, EY, EZ, PI, V, fk, from_world, fixq, tr, unit, length, rotvec, expv,
                   align, index, xyz, mat, quat, qtime, blend, par, ease, mv, smooth, ry, smoother)


def fruit_bowl():
    from ways13 import perform, Sweep
    from dataclasses import asdict
    from delivery13 import journey, room
    from travel_cup13 import handoff
    from porter13 import parcels, NS
    from reroute_item13 import ErrandPlus
    from objects12 import flat_room, stand_table, turn_part, object_motion

    def base(pars):
        return dict(speed=1.26,gait='walk',hz=60,life=.91,seed=133012,phase=.24,seconds=5.8)|pars

    def place(point):
        x,z,ht,t=point
        return dict(x=x,z=z,height=ht,alongside=t)

    def trial(params,world):
        source=place(world['start']);target=place(world['finish'])
        item=dict(start=source,finish=target,kind='orange',radius=.038,name='橘子')
        return (params|dict(parcels=[item]))

    def scene(a,world):
        x,z,y,_=world['start'];u,w,h,_=world['finish']
        scene=flat_room('取橘入碗',-3.7,5.,8.)
        scene['blocks']+=stand_table([x+.137,0.,z],y,PI/2,.90,.49)
        # A low porcelain serving bowl. The seat for the fruit is above the tabletop.
        height=h-.016
        scene['blocks']+=stand_table([u-.079,0.,w],height,-PI/2,.85,.51)
        base=[u,height,w];jade=[.067,.387,.351];cream=[.97,.944,.85];gold=[.837,.594,.26];rim=[.19,.522,.488]
        profile=[[.0,0.,jade],[.0,.055,jade],[.006,.055,jade],[.009,.075,jade],[.015,.097,rim],[.030,.115,rim],[.044,.127,jade],[.048,.129,gold],[.051,.128,gold],[.052,.123,cream],[.049,.121,cream],[.033,.109,cream],[.019,.087,cream],[.016,.044,cream],[.016,0.,cream]]
        scene['blocks'].append(turn_part(base,profile,jade,detail=48))
        scene['objects']=a.scene['objects']
        a.scene=scene

    def nav(cfg):
        q=Sweep(**cfg)
        x,b,cues=perform('Arc',asdict(q))
        t=np.arange(len(x))/q.hz
        body,r=fk(x); w=b.window; path=b.path[w].copy();path[:,1]=.0
        heading=b.heading[w]
        return NS(hz=q.hz,t=t,base=x,zero=t*.0,pre=r,body=body,root=x[:,:3],path=path,heading=heading,
               axes=ry(heading),v=b.v[w],cues=cues)

    def walk_arc(opts,world):
        p=nav(opts)
        task=ErrandPlus(**trial(base(dict(seconds=p.t[-1],phase=opts['clock'],speed=opts['enter'])),world))
        p.p=task
        a=journey(p,parcels(task),None,handoff)
        room(a)
        x=fixq(from_world(a.root,a.r))
        x[:,[0,2]]=a.base[:,[0,2]]
        if not a.changed:
            for j in [1,69,70,71,72,83,84,85,86]:
                i=3+index[j]*4
                x[:,i:i+4]=a.base[:,i:i+4]
        scene(a,world)
        return x,a

    def track(x,a,gain=.66):
        # Keep attention on the final portion of each handoff. A capped correction
        # is shared by the neck and head, leaving the gaze lead into the turn.
        p,r=fk(x);t=a.t;delta=np.zeros((len(t),3))
        for f in a.trips:
            for g in (f.incoming,f.outgoing):
                if g is None:continue
                hit=t[g.touch];dt=t-hit
                toward=unit(g.point-p[5])
                fwd=mv(r[5],EZ)
                want=rotvec(align(fwd,toward))
                err=length(want)
                w=smoother(dt,-.36,-.10)*(1.-smoother(dt,-.038,.408))
                amp=np.minimum(np.maximum(err-.145,0)*gain,.365)*w
                delta+=unit(want)*amp[:,None]
        delta=smooth(delta,.084*a.hz)
        for j,frac in ((4,.42),(5,1.0)):r[j]=expv(delta*frac)@r[j]
        # Ease the overall direction as the next step starts. Filter world attitude
        # over a short span to avoid releasing the target in one head flick.
        for j,sig in ((4,.059),(5,.077)):
            r[j]=mat(unit(smooth(qtime(quat(r[j])),sig*a.hz)))
        y=fixq(from_world(p[1],r))
        out=x.copy()
        for j in (4,5):
            s=3+index[j]*4
            out[:,s:s+4]=y[:,s:s+4]
        return out

    def cradle(x,a,bias=.185):
        # Bring the outside hand closer to the ribs during a turn. Rotate the
        # entire chain and held object together, never bending the wrist to lead.
        f=a.trips[0];s=f.s; t=a.t
        if not (f.got and f.placed):return x
        p,r=fk(x)
        tip=f.incoming.touch;end=f.outgoing.touch
        grip=smoother(t,t[tip]+.16,t[tip]+.61)*(1.-smoother(t,t[end]-.67,t[end]-.20))
        rate=smooth(np.abs(np.gradient(a.heading))*a.hz,.13*a.hz)
        envelope=grip*(.33+.67*ease(rate,.15,2.1))
        axis=(33 if s>0 else 7)
        w=-bias*envelope
        rot=a.axes@xyz(w*.47,s*w,s*w*.27)@tr(a.axes)
        for j in range(axis,axis+18):r[j]=rot@r[j]
        origin=p[axis]
        for k in ('actual','center'):
            path=getattr(f,k)
            setattr(f,k,origin+mv(rot,path-origin))
        f.rotation=rot@f.rotation
        parts=a.scene['objects'][0]['blocks']
        a.scene['objects'][0]=object_motion('橘子',t,f.center,f.rotation,parts)
        y=fixq(from_world(p[1],r))
        out=x.copy()
        start=3+index[axis]*4
        out[:,start:start+4]=y[:,start:start+4]
        return out

    def final(opts,world):
        x,a=walk_arc(opts['trajectory'],world)
        x=cradle(x,a,opts['carry'])
        x=track(x,a,opts['look'])
        return x,a

    plan={'trajectory': {'turn': -180.0,
                    'enter': 1.19,
                    'apex': 0.79,
                    'exit': 1.12,
                    'width': 1.816848281642917,
                    'before': 1.43,
                    'after': 2.553151718357083,
                    'clock': 0.12,
                    'seed': 133012,
                    'hz': 60,
                    'life': 0.91,
                    'tightness': -0.25,
                    'arm': 0.92},
     'carry': 0.221,
     'look': 0.65}

    x,info=final(plan,{'start': [0.493, 1.74, 0.825, 1.4], 'finish': [-1.359, 0.78, 0.829, 4.27]})
    if not all(item.placed for item in info.trips):
        raise ValueError("Missed the bowl")

    stage=Stage(info.scene['name'],Actor(x),scene=info.scene)
    stage.labels(*info.events)
    return stage


def close_drawer():
    from drawer12 import Drawer, stage_pull, drawer_body, drawer_other, drawer_grip, cabinet
    from objects12 import flat_room, stand_object, object_motion

    def settings():
        return {'height': 0.788,
        'offset': 0.071,
        'slide': 0.257,
        'inset': 0.117,
        'reach': 0.481,
        'hand': 'right',
        'turn': -93.0,
        'shelf': 0.745,
        'bowl_side': 0.139,
        'bowl_front': 0.458,
        'radius': 0.037,
        'delay': 0.036,
        'speed': 1.19,
        'pace': 1.187,
        'urgency': 1.0,
        'crossing': 2.94,
        'approach': 1.084,
        'life': 0.877,
        'hz': 60,
        'seed': 1707}

    def operate(c):
        cfg=settings()|{k:c[k]for k in ('turn','pace','urgency')}
        budget=c['wait']+c['push']-c['overlap']
        p=Drawer(**(cfg|dict(delay=c['look']+budget))).closed()
        a=stage_pull(p)
        a.grab-=budget
        stamp=a.grab
        begin=a.grab+c['wait']
        end=begin+c['push']
        a.grab=end-.036
        drawer_body(a)
        if c.get('follow'):
            # Recover across the drawer instead of raising the torso too early.
            # Protract the shoulder on the closing side as the fruit clears.
            push=smoother(a.t,begin-.13,end-.03)*(1-smoother(a.t,end+.012,end+.375))
            a.r[32]=a.r[32]@xyz(a.zero,-.21*push,-.122*push)
            a.r[3]=a.r[3]@xyz(.076*push,-.083*push,a.zero)
            take=smoother(a.t,a.finish-.24,stamp-.012)*(1.-smoother(a.t,stamp+.03,begin+.15))
            a.r[6]=a.r[6]@xyz(a.zero,.175*take,.109*take)
        a.grab=stamp
        drawer_other(a)
        # Clear the upper lip first. The original stand-in object in the cabinet
        # is coupled to the pulling hand until the other hand takes it.
        close=smoother(a.t,begin,end)
        a.handle+=EZ*(p.slide*close[:,None]);a.tray+=EZ*(p.slide*close[:,None])
        a.grab=end+.034
        drawer_grip(a)
        a.grab=stamp
        if c.get('follow'):
            # The next destination is known once the push has begun. Lead with the
            # head without letting the chest outrun the supporting leg.
            v=smoother(a.t,begin+.09,end+.225)*(1-smoother(a.t,end+.23,end+.634))
            for j,wt in [(4,.44),(5,1.)]:
                a.r[j]=ry(-.38*wt*v)@a.r[j]@xyz(-.125*wt*v,a.zero,a.zero)
        a.grab=stamp
        cab,face=cabinet(a)
        room=flat_room('取物后关抽屉',-1.78,max(5.,a.first[2]+1.74),width=10.)
        room['blocks'].extend(cab)
        # Stop the demonstration in the outgoing walk, before any second task.
        n=round((a.step+1.40)*a.hz)+1
        assert n<len(a.t) and a.t[n-1]<a.put-1.62
        room['objects']=[object_motion('抽屉',a.t[:n],a.tray[:n],ID,face),object_motion('橘子',a.t[:n],a.object[:n],a.orient[:n],stand_object('orange',p.radius,p.radius*2.))]
        a.scene=room
        x=fixq(from_world(a.root,a.r))[:n]
        a.events=[['看向把手',float(a.c-.74)],['握把',a.c],['拉开',a.finish],['左手取出',a.grab],['右手推回',begin],['关好',end],['转身离开',a.step]]
        a.events=[[k,round(float(t),4)]for k,t in a.events]
        a.end=end;a.begin=begin
        return x,a

    plan={'look': 0.024,
     'wait': 0.218,
     'push': 0.396,
     'overlap': 0.074,
     'urgency': 1.062,
     'turn': -91.0,
     'pace': 1.229,
     'follow': True}

    x,info=operate(plan)

    stage=Stage(info.scene['name'],Actor(x),scene=info.scene)
    stage.labels(*info.events)
    return stage


def bench_read():
    from seat12 import seat
    from grip12 import shape_at, bend_pose, shaped_fingers
    from reach12 import hand_orientation, palm_frame
    from delivery13 import combine
    from objects12 import place_parts, object_motion

    def reading(**kw):
        return dict(height=.452,style='bench',start='walk',end='walk',hands='loose',entry=95.,exit=75.,wait=4.19,speed=1.14,pace=1.18,lean=8.,seed=1147,hz=60)|kw

    def surface():
        cover=[.094,.268,.289];gold=[.809,.52,.28];paper=[.992,.932,.761];ink=[.43,.34,.25]
        book=[box([0,-.01,0],[.232,.007,.155],cover),box([0,0,0],[.224,.014,.147],paper),
              box([0,.0071,0],[.005,.001,.148],gold)]
        for sign in (-1,1):
            for j in range(6):book.append(box([sign*.057,.0076,.047-.015*j],[.06 if j in (0,5)else .08,.0008,.003],ink))
        leaf=[box([.054,0,0],[.108,.002,.144],paper)]
        for j in range(6):leaf.append(box([.056,.0001,.047-.015*j],[.06 if j in (0,5)else .08,.0024,.003],ink))
        return book,leaf

    def arm(r,p,sign,point,finger,palm,pole,weight,flex):
        w=9 if sign<0 else 35
        hand=hand_orientation(sign,unit(finger),unit(palm))
        profile=shape_at(sign,'fruit',.037,weight*.0)
        b,mid=palm_frame(sign)
        profile.origin=np.broadcast_to(.78*mid+.022*b[:,2],(len(weight),3))
        init=r.copy()
        bend_pose(r,p[1],sign,point,hand,pole,profile,weight,60,soft=.036)
        for j in range(w+1,w+16):r[j]=r[par[j]]@tr(init[par[j]])@init[j]
        shaped_fingers(r,sign,profile,weight,flex)

    def build(c):
        cfg=reading(**{k:c[k]for k in ('speed','pace','lean','wait')})
        x,a=seat(cfg,True)
        t=a.t[a.keep]-a.t[a.keep][0];z=t*0; p,r=fk(x)
        seat0=np.array(a.scene['blocks'][2]['c'])
        get=a.events[2][1]+c['lead'];up=get+c['raise_s'];flip=up+c['hold']
        done=flip+c['page'];put=a.events[4][1]-.41
        lower=put-c['raise_s']
        assert done<lower+.12
        origin=seat0+V(-.334,.148,.053)
        for j,tone in enumerate([[.125,.286,.26],[.628,.342,.212],[.69,.498,.256],[.247,.379,.325]]):
            mid=origin+V(.0,-.028-j*.029,.0)
            a.scene['blocks']+=place_parts(mid,ry(.047*j),[box([0,0,0],[.198,.028,.139],tone),box([.0,.0,.004],[.194,.019,.14],[.948,.847,.732])])
        g=smoother(t,get,up);l=smoother(t,lower,put);w=g-l
        look=smoother(t,get-.56,get-.027)*(1-smoother(t,put-.048,put+.44))
        ph=smoother(t,flip,done)
        left=look-w
        post=V(.0*z-.024,.706+z,.311+.01*np.cos(t*3))
        center=combine(np.broadcast_to(origin,p[1].shape),p[1]*[1,0,1]+post,w)
        lift=4*w*(1.-w)
        center+=V(-.028*lift,.101*lift,.04*lift)
        rot=xyz(-w*c['pitch'],.19*left*w,z-.02*w)
        page=rot@xyz(z,z,PI*ph)
        shade=surface()
        a.scene['objects']=[object_motion('书',t,center,rot,shade[0]),object_motion('书页',t,center+mv(rot,EY)*.010,page,shade[1])]
        review=c.get('review',False)
        lean=left*(.168 if review else .104)
        for k,b in [(2,.44),(3,.83),(6,1.),(32,1.)]:r[k]=r[k]@xyz(lean*b,(-.41 if review else -.25)*b*left,(.153 if review else .118)*left*b)
        for k,b in [(4,.32),(5,.82)]:
            delta=rotvec(align(mv(r[k],EZ),unit((center-p[k]) if not review else center-p[k]+V(.022*w*np.sin(3.27*t),.0,.042*left))))
            r[k]=expv(smooth(delta*(b*look)[:,None],.064*60))@r[k]
        nw=smoother(t,get-.47,get-.05)*(1-smoother(t,put+.04,put+.454))
        hold=center+mv(rot,V(-.078+(.032*left if review else 0.),.002+z,-.043+z))
        hold+=EY*(.063*4*nw*(1.-nw))[:,None]
        arm(r,p,-1,hold,V(.62-.39*left,-.58*left+.42*w,.78+z),V(.68+z,.39-.99*left,-.1+z),V(-.92+(.54*left if review else z),-.65+z,-.34+z),nw,.34*look)
        support=center+mv(rot,V(.089,.0,-.052))
        dotp=center+mv(rot,V(.0,.021,0.))+mv(page,V(.079,.008,-.027))
        turn=smoother(t,flip-.29,flip+.05)*(1.-smoother(t,done-.02,done+.41))
        target=combine(support,dotp,turn)
        target+=V(.018+z,.112+z,.0)*(4.*turn*(1.-turn))[:,None]
        rw=smoother(t,get+.14,up-.054)*(1.-smoother(t,lower+.04,put-.147))
        arm(r,p,1,target,V(-.46-.18*turn,.29-.75*turn,.81+z),V(-.74+z,.33-1.1*turn,-.2+z),V(.76+z,-.85+z,-.38+z),rw,.31-.22*turn)
        if review:
            # During withdrawal the free forearm may flip between solutions as
            # the palm target loses its influence. Relax the arm in a short window
            # after the book is supported, preserving finger angles and the spine.
            old=r.copy()
            free=smoother(t,put+.008,put+.119)*(1.-smoother(t,put+.402,put+.66))
            for k in (7,8,9):
                soft=mat(unit(smooth(qtime(quat(old[k])),.042*a.hz)))
                r[k]=blend(old[k],soft,free)
            for k in range(10,25):r[k]=r[par[k]]@tr(old[par[k]])@old[k]
        y=fixq(from_world(p[1],r))
        a.events=sorted(a.events+[['拿起书',get],['阅读',up],['翻页',flip+.5*c['page']],['放回',put]],key=lambda e:e[1])
        a.obj=center;a.at=[get,up,flip,done,put];a.target=[hold,target]
        return y,a

    plan={'speed': 1.165,
     'pace': 1.231,
     'lean': 10.8,
     'wait': 4.51,
     'lead': 0.458,
     'raise_s': 0.765,
     'page': 0.97,
     'hold': 0.62,
     'pitch': 0.643,
     'review': True}

    x,info=build(plan)

    stage=Stage(info.scene['name'],Actor(x),scene=info.scene)
    stage.labels(*info.events)
    return stage


def make_room(task,options):
    if options:
        raise ValueError('Archived recipes take no overrides')
    routines={'fruit_bowl':fruit_bowl,
              'close_drawer':close_drawer,
              'bench_read':bench_read}
    return routines[task]()
