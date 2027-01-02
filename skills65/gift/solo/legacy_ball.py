"""Three original one-actor ball and fruit actions on the public skeleton."""
from am import *
from control import Actor, phase, guide
from dynamics import flight, spin
from assembly import Stage, canvas_ball, BLUE, PAIR


def action(n,out,stage,*unused,**camera):
    """Leave export to the host. Its public viewer chooses the camera."""
    return stage



def mask(t,a,b=None,pre=.41,post=.42):
    return phase(t,a,b,rise=pre,fall=post)


def close(t,a,b=None):
    return mask(t,a,b,.19,.239)


def planted(seconds=5,*,pos=(0,0,0),heading=0.,seed=11,**kw):
    return Actor.make('stand',seconds=seconds,at=pos,facing=heading,seed=seed,**(dict(stagger=.108,stance=.252,arm=.89)|kw))


def hands(a,ball,curve0,on,close,radius=.095,name='接球',direction=0.,opening=0.):
    t=a.t;R=ry(arr(direction,a.n)*RAD)
    for s in PAIR:
        goal=curve0+mv(R,V(s*(.815*radius+opening),-.032,-.011))
        fingers=mv(R,V(-.334*s,.294,1.))
        palm=mv(R,V(-s,.257,.071))
        a.hold(s,goal,on=on,close=close,kind='flat',axis=fingers,inward=palm,name=name,
               pole=mv(R,V(.625*s,-.716,-.728)))
    return ball


def bounce(out,n=5):
    a=planted(3.75,stagger=.162,stance=.268,seed=435)
    t=a.t
    release=.737;stamp=1.521
    r=.093
    ready=phase(t,1.03,1.71,rise=.89,fall=.78)
    catch=phase(t,1.68,1.74,rise=.25,fall=.69)
    side=phase(t,1.44,1.75,rise=.873,fall=.905)
    turn=phase(t,.68,1.315,rise=.652,fall=.936)
    a.support(down=.073*ready+.046*catch,back=.026*ready,side=-.049*side,pitch=5.*ready,twist=-6.7*turn,spread=4.*side)
    a.torso(12.*ready-3.55*catch,-11.8*turn,-1.34*turn)
    baseline=a.point([0.,.123,.279],drift=.056)
    receive=guide(t,(.86,[-.073,.971,.551]),(1.325,[-.073,.966,.464]),
      (stamp,[-.058,1.028,.439]),(1.77,[-.024,1.018,.34]),(2.33,[.0,1.117,.261]),(3.34,[.013,1.069,.254]))
    receive+=.37*(baseline-smooth(baseline,13.))
    x=flight(t,[-.811,1.23,3.399],receive,release,stamp,bounce=(r,.866),windup=0.,cushion=.141)
    # Keep tracking the actual ball until the two wrists have absorbed its velocity.
    use=mask(t,stamp-.047,None,.342)
    absorb=receive+np.clip(x.center-receive,-.074,.074)*smoother(t,stamp-.075,stamp)[:,None]
    spread=.076*phase(t,1.216,1.324,rise=.382,fall=.186)
    hands(a,x,smooth(absorb,2.55),use,close(t,stamp+.052),r,direction=-9.*turn,opening=spread)
    gaze=phase(t,.25,1.97,rise=.24,fall=.563)
    a.look_at(x.center,gaze*.926,lead=.041,vertical=46.,rate=172.,response=.077)
    item=Rigid(x.center,spin(t,EX,-1.64,release,stamp+.124,accel=True))
    stage=Stage('侧身接反弹球',a,space=(-1.63,4.5,4.9))
    stage.add('训练球',item,canvas_ball(r,BLUE),show=release)
    stage.labels(('追视',.591),('触地',x.impact),('接住',stamp),('收稳',2.31))
    return action(n,out,stage,'视线跟随来球，左移重心，双手迎球并顺势屈肘。',stamp,-26.,el=14.,zoom=.716)


def running_pass(out,n=6):
    t=clock(4.37)
    a=Actor.make('run',speed=2.801,seconds=t[-1],seed=935,tempo=1.02,arm=.86)
    release=2.14;end=2.807
    press=phase(t,release-.195,release-.145,rise=.395,fall=.228)
    turn=phase(t,release-.22,release+.072,rise=.686,fall=.447)
    extend=phase(t,release+.039,release+.068,rise=.315,fall=.461)
    a.torso(2.8*press,23.4*turn,-2.52*turn)
    head=a.point([2.31,.373,3.072],heading=0.,drift=.132)
    a.look_at(head,phase(t,release-.472,end+.013,rise=.484,fall=.467),lead=.11,vertical=23.)
    az=32.*turn;R=ry(az*RAD)
    root=smooth(a.root,2.2)
    send=root+mv(R,V(.012*np.sin(3.16*t),.254-.091*press+.128*extend,.249-.03*press+.186*extend))
    target=send[round(release*60)]+mv(ry(32*RAD),[0.,.263,4.55])
    flight_q=flight(t,send,target,release,end,windup=.133,cushion=0.)
    a_goal=send+np.where((t<=release)[:,None],flight_q.center-send,0.)
    on=phase(t,None,release+.035,fall=.45)
    hands(a,flight_q,smooth(a_goal,2.45),on,phase(t,None,release-.038,fall=.081),name='传球',direction=az,opening=.055*extend*smoother(t,release-.029,release+.181))
    stage=Stage('跑动传球',a)
    stage.add('训练球',Rigid(flight_q.center,spin(t,EY,1.154,release,end)),canvas_ball(.098),hide=end)
    stage.labels(('看向同伴',release-.65),('收球蓄力',release-.154),('传出',release),('恢复摆臂',release+.518))
    return action(n,out,stage,'向右前方的画外同伴传球，出球后继续跑动，步速独立于手部。',release,-41.,el=11.,zoom=.775)


def toss(out,n=8):
    a=planted(4.84,stance=.216,stagger=.047,seed=502)
    t=a.t;first=1.06;second=1.854;third=2.68;last=3.511
    # Two separate catches. All poses and the fruit have the same clock.
    f1=phase(t,first+.28,second-.27,rise=.528,fall=.638)
    f2=phase(t,third+.27,last-.3,rise=.482,fall=.68)
    lead=phase(t,first,first+.16,rise=.352,fall=.45)-phase(t,third,third+.16,rise=.381,fall=.45)
    compress=phase(t,first-.25,first-.19,rise=.345,fall=.295)+phase(t,second+.103,second+.159,rise=.204,fall=.247)
    compress+=phase(t,third-.22,third-.19,rise=.305,fall=.293)+phase(t,last+.092,last+.175,rise=.206,fall=.29)
    a.support(down=.036*compress,pitch=2.*compress,side=.023*lead)
    a.torso(4.6*compress,-5.21*lead)
    root=smooth(a.root,3.)
    right=guide(t,(.20,[.211,.136,.263]),(first-.252,[.238,.012,.264]),(first,[.173,.24,.279]),
       (first+.123,[.18,.332,.28]),(2.23,[.234,.083,.249]),(last-.153,[.232,.282,.301]),
       (last,[.201,.231,.312]),(last+.225,[.214,.061,.248]),(4.1,[.171,.219,.281]))
    left=guide(t,(.50,[-.206,.013,.227]),(second-.177,[-.232,.303,.308]),(second,[-.194,.218,.297]),
       (second+.21,[-.217,.062,.274]),(third-.252,[-.222,.031,.245]),(third,[-.176,.229,.296]),
       (third+.15,[-.169,.33,.292]),(3.92,[-.227,.023,.22]))
    right+=root;left+=root
    one=flight(t,right,left,first,second,windup=.12,cushion=.139)
    two=flight(t,left,right,third,last,windup=.122,cushion=.138)
    path=np.where((t<(second+third)*.5)[:,None],one.center,two.center)
    for sign,q in ((1,right),(-1,left)):
        u=(t<first)| (t>last)if sign==1 else (t>=second)&(t<third)
        goal=np.where(u[:,None],path,q)
        squeeze=(phase(t,None,first-.119,fall=.222)+phase(t,last+.146,4.78,rise=.215))if sign==1 else phase(t,second+.134,third-.108,rise=.213,fall=.211)
        use=(.87+.13*np.clip(squeeze+.48,0,1))if sign==1 else phase(t,1.304,2.925,rise=.858,fall=.974)
        hand=reach12.hand_orientation(sign,vec([-sign*.22,.16,.956],a.n),vec([-sign*.18,1.,-.08],a.n))
        a.hold(sign,goal,on=use,close=.08+.858*squeeze,kind='fruit',radius=.042,hand=hand,pole=[.472*sign,-1.,-.76],name='橘子')
    a.look_at(path,phase(t,.48,last+.427,rise=.45,fall=.73)*.835,lead=.067,vertical=34.,rate=152.,response=.098)
    scene=Stage('左右手抛接',a)
    scene.add('橘子',Rigid(path,spin(t,EY,.83,first,second)@spin(t,EX,-.78,third,last)),stand_object('orange',.043,.086))
    scene.labels(('右手抛',first),('左手接',second),('左手抛',third),('右手接',last))
    return action(n,out,scene,'右手将橘子抛给左手，手腕和膝盖缓冲接住，再从左手抛回右手。',second,24.,10.,bias=.151,zoom=.758)


MOVES={'bounce':bounce,'running_pass':running_pass,'toss':toss}


def make_ball(task,options):
    key=task.removeprefix('ball.')
    if key not in MOVES or options:
        raise ValueError('Expected a registered fixed ball routine')
    return MOVES[key](None)
