"""Rebuild the 13.6 B running catch and C umbrella wave at their original 60 Hz.
The two archived takes keep their original poses, approach and grip settings.
"""
import numpy as np
from am import (Body,Rigid,generate,alpha,curve,smoother,mix,V,EX,EY,EZ,ID,PI,
                smooth,mv,xyz,ry,degrees,length,flat_room,round_shape,
                turn_part,cylinder,align)
from assembly import Stage


S=(-1,1)
ink=[.115,.237,.261]
jade=[.087,.534,.516]
aqua=[.266,.712,.643]
brass=[.951,.655,.191]
wood=[.704,.404,.211]
cream=[.988,.881,.682]
red=[.913,.311,.159]
chalk=[.953,.943,.871]

def bar(p,q,r,c,n=12):
    p,q=np.asarray(p),np.asarray(q)
    v=q-p
    return cylinder((p+q)*.5,r,length(v),c,align(EY,v),n)

def scene(name,actor,margin=1.4,width=4.):
    path=actor.root[:,2]
    d=flat_room(name,min(path)-margin,max(path)+margin,width)
    d['objects']=[]
    return d

def canopy():
    p=[cylinder([0,.313,0],.009,.693,ink),cylinder([0,0,0],.017,.153,wood),
       cylinder([0,-.081,0],.022,.018,brass),cylinder([0,.692,0],.012,.076,brass)]
    p.append(turn_part([0,0,0],[[.512,.517,brass],[.523,.525,jade],[.576,.46,jade],[.626,.359,aqua],[.661,.219,aqua],[.678,.09,jade],[.68,0,ink],[.673,0,aqua],[.672,.09,aqua],[.655,.219,jade],[.620,.359,jade],[.57,.46,jade],[.519,.519,brass],[.512,.517]],jade,detail=12))
    for k in range(12):
        f=mv(ry(k*PI/6),EZ)
        p.extend([bar(.647*EY,.508*EY+.516*f,.0049,ink,7),
                  bar(.447*EY,.566*EY+.3*f,.0038,ink,7),round_shape(.51*EY+.518*f,.008,1.21,brass)])
    return p

def act08():
    a=Body(generate('walk',seconds=5.08,speed=1.04,seed=73,life=.88))
    t=a.t
    notice=alpha(t,.44,1.23,3.64,4.74)
    wave=alpha(t,1.01,1.67,3.64,4.29)
    a.torso(2.2*alpha(t,.81,1.1,1.19,1.56),8*notice,-3.5*notice)
    c=smooth(a.root,2.5)+V(-.194-.028*notice,.259+.039*notice,.197+.011*np.sin(4*t))
    u=Rigid(c,degrees(-13+1.5*np.sin(2.7*t),8*np.sin(1.23*t),-8.3+2.3*np.cos(1.8*t)+6*notice))
    u.attach(a,-1,[0,0,0],1,1,'shaft',solver='classic',axis_mode='directed',inward=EX,pole=V(-.5,-1,-.97))
    a.look(a.root+V(2,.66,3.89-.704*t),notice*.88)
    side=curve(t,(1.31,.15),(1.7,1),(2.05,-.86),(2.46,1),(2.83,-1),(3.22,.89),(3.55,-.64),(3.91,.39))
    swing=.72*side
    raised=a.at(33)+V(.187+.127*side,.237+.043*np.cos(1.8*side)+.031*wave-.039*(t-2.47)**2,.165-.051*side+.016*np.sin(t*6.))
    hand=V(np.sin(swing),np.cos(swing),.044)
    a.grip(1,raised,wave,.8,'flat',solver='classic',axis=hand,inward=V(.45,0,1),pole=V(.69,-.88,-.43))
    top=t[np.argmax(a.at(35)[:,1])]
    sc=scene('路上遇见熟人',a)
    sc['objects']=[u.prop('umbrella',canopy())]
    return _stage(a,sc,[['望向路边',.9],['举手',1.65],['对齐',top],['放下手',4.23]],'左手举伞行走，看到右侧熟人后偏头致意，右手举高往复招手，再放下手向前走。')


def _stage(actor,scene,events,note):
    stage=Stage(scene['name'],actor,scene=scene).labels(*events)
    stage.meta['note']=note
    return stage


def catch():
    a=Body(generate('run',seconds=3.6,speed=2.67,seed=753,arm=.85))
    red=(.875,.295,.19)
    cream=(.987,.91,.701)
    t=a.t;tc=1.1
    expect=alpha(t,.08,.76,1.1,1.63);sink=alpha(t,1.08,1.26,1.3,1.68)
    a.torso(3.5*sink,16*expect-5*sink,-3*expect+4*sink)
    palm=a.root+curve(t,(0,(.12,.25,.278)),(.86,(.153,.417,.37)),(tc,(.128,.442,.45)),(1.21,(.081,.333,.339)),(1.36,(.01,.246,.249)),(1.63,(-.012,.288,.253)),(2.17,(-.05,.235,.236)),(3.6,(-.025,.24,.235)))
    palm+=smoother(t,1.55,1.92)[:,None]*V(.023*np.sin(8.37*t),.021*np.sin(16.81*t-.6),.011*np.sin(8.34*t+.55))
    hit=palm[round(tc*60)]
    u=np.minimum(t-tc,0)
    ball=palm.copy()
    ball[t<tc]=(hit+V(-2.58*u,-4.98*u-4.905*u**2,-.76*u))[t<tc]
    # A short compression interval distributes the impulse across a few frames.
    shock=alpha(t,tc-.109,tc-.048,tc+.055,tc+.123)
    ball+=shock[:,None]*(smooth(ball,1.61)-ball)
    palm+=shock[:,None]*(smooth(palm,1.61)-palm)
    rot=degrees(-375*u+92*smoother(t,tc,1.49),142*u+28*smoother(t,1.48,2.13),13*np.sin(3.92*t))
    a.look(ball,.78*alpha(t,-.45,.33,1.27,1.87),tilt=39)
    for s in S:
        pad=curve(t,(0,.142),(.81,.167),(1.01,.128),(1.13,.066),(1.36,.067),(3.6,.067))
        hand=palm+V(s*pad-.011*(s<0)*smoother(t,.99,1.2),-.026,-.02-.05*alpha(t,.5,.82,.92,1.12))
        a.grip(s,hand,smoother(t,.38+.041*s,.968+.028*s),smoother(t,1.046,1.207)*.451,'fruit',solver='classic',axis=V(0,1,-.34),inward=V(-s,.32,.21),radius=.046,pole=(s*.84,-.89,-.43))
    parts=[round_shape((0,0,0),.107,1,red)]
    for r in [ID,degrees(90),degrees(0,0,90)]:parts.append(cylinder((0,0,0),.1081,.01,cream,r))
    sc=flat_room('迎球跑动',-1.4,a.root[-1,2]+1.5,7)
    sc['objects']=[Rigid(ball,rot).prop('训练球',parts)]
    return _stage(a,sc,[('盯球',.22),('伸手',.67),('对齐',tc),('屈肘缓冲',1.36),('带球跑',1.79)],'跑动中朝右前方迎球，双掌收拢，顺着来球方向屈肘缓冲，收至胸腹前继续跑。')

MIX={'Mix136Q03MainB':catch,'Mix136Q08MainC':act08}


def make_mix(task,options):
    if task not in MIX:
        raise ValueError('Unknown mixed scene')
    if options:
        raise ValueError('This is a fixed take')
    return MIX[task]()
