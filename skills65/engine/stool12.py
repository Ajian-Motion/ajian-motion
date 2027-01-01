"""Side-load and leave a high seat. Joint-space support pivots over a bar.
The two learned transfers have different clocks. The second is not a reversal."""
from seat12 import *
from chair_field12 import model_folder,phase_terms,lru_cache
@dataclass
class Stool:
    height:float=.751
    footbar:float=.249
    first:str='right'
    leave:str='right'
    action:str='both'
    tempo:float=1.
    hold:float=1.171
    before:float=.682
    after:float=.623
    width:float=.202
    yaw:float=77.
    look:float=-7.
    lean:float=6.
    hands:str='thighs'
    life:float=.95
    seed:int=595
    hz:int=60
    def closed(self):
        assert self.first in ('left','right')and self.leave in ('left','right')
        assert self.action in ('enter','leave','both')
        assert self.hands in ('thighs','loose')
        assert .66<=self.height<=.789 and .13<=self.footbar<=.327
        assert .403<=self.height-self.footbar<=.56
        assert .78<=self.tempo<=1.275 and .376<=self.hold<=6
        assert .43<=min(self.before,self.after)and max(self.before,self.after)<=4.
        assert .177<=self.width<=.261 and 53.<=self.yaw<=94. and -42.<=self.look<=42.
        assert -.0<=self.lean<=17. and 30<=self.hz<=120 and 0.<=self.life<=1.18
        return self
@lru_cache(1)
def model_stool():
    with np.load(model_folder()/'I5/footbar.npz',allow_pickle=False)as m:return dict(m)
def field(u,up):
    m=model_stool()
    y=phase_terms(np.clip((u+.65)/2.3,0,1.),m['beta'].shape[1])@m['beta'][int(up)]
    return dict(zip(m['names'].tolist(),y.T))
def plan_stool(p):
    a=1 if p.first=='right'else -1
    b=1 if p.leave=='right'else -1
    h=p.hz
    rng=np.random.default_rng(p.seed)
    randomness=rng.normal(size=4).clip(-1.4,1.4)*p.life
    lap=(1.221+.058*randomness[0])/p.tempo
    stand=(.941+.035*randomness[1])/p.tempo
    start=p.before+.624*lap
    end=start+lap*1.495+p.hold+.585*stand
    t=np.arange(int(round((end+stand*1.716+p.after)*h))+1)/h
    u=(t-start)/lap;v=(t-end)/stand
    enter,leave=field(u,0),field(v,1)
    rest=smoother(u,1.128,1.64)*(1.-smoother(v,-.737,-.357))
    if p.action=='enter':keep=slice(0,1+round((end-.617*stand)*h))
    elif p.action=='leave':keep=slice(round((start+1.508*lap)*h),len(t))
    else:keep=slice(0,len(t))
    return SimpleNamespace(p=p,hz=h,t=t,zero=t*.0,enter=enter,leave=leave,u=u,v=v,rest=rest,lag=lap,outlag=stand,
           sit=start,rise=end,first=a,exit=b,keep=keep,life=randomness,chair=V(.0,.0,.0))
def stool_body(a):
    p=a.p;t=a.t;hz=a.hz;z=a.zero;u=a.u;v=a.v
    di=a.first;do=a.exit
    en=a.enter;lv=a.leave
    phi=2.*PI*(t*.451+p.seed*.0701)
    extra=(.66*np.sin(phi)+.34*np.cos(1.399*phi))*p.life
    fade=smoother(u,-.638,-.181)
    drop=smoother(u,1.105,1.712)
    surge=smoother(v,-.711,-.224)
    recover=smoother(v,1.066,1.579)
    a.startle=fade;a.stop=recover
    def cue(k,start,rest,end,sign=False):
        lo=di if sign else 1.
        hi=do if sign else 1.
        inside=mix(mix(start,en[k]*lo,fade),rest,drop)
        return mix(mix(inside,lv[k]*hi,surge),end,recover)
    # Determine which side of a narrow stool remains clear. Relate hip
    # drift to measured transfer rather than moving with a constant curve.
    lateral=cue('body',-di*.318,.0,do*.411,True)
    lateral+=.012*extra*mix(1.,.48,a.rest)
    depth=cue('depth',.069,.0,.127)
    depth+=.026*smoother(u,-.151,.254)*(1.-smoother(u,.402,1.022))
    level=smoother(u,.275,1.087)*(1.-smoother(v,.136,.849))
    low=cue('height',.892,.851,.89)
    goal=p.height+.0945+.091*(p.height-p.footbar-.495)
    y=low+(goal-.853)*level
    y=mix(y,goal,a.rest)
    y+=.0024*extra-.0043*np.exp(-((u-.969)/.133)**2)
    side_drop=ease(p.height,.746,.789)*(1.-ease(p.yaw,56.,87.))
    lateral+=do*.045*side_drop*np.exp(-((v-.167)/.296)**2)
    y-=.011*side_drop*np.exp(-((v-.156)/.282)**2)
    a.root=V(lateral,y,depth)
    # Angles are relative to the seat. Move the eyes first. The thorax can
    # lag behind the head while the free hand comes around the front edge.
    # Attention can turn earlier than the pelvis. Spread the gaze over
    # the preceding rest when the requested look points away from exit.
    glance=mix(mix(di*9.,en['face']*di,fade),p.look,drop)
    early=smoother(v,-1.112,-.184)
    gaze=mix(mix(glance,do*lv['face'],early),do*p.yaw,recover)
    hip=cue('heading',di*13.,.0,do*p.yaw,True)
    rib=cue('ribs',di*13.,p.look*.17,do*p.yaw,True)
    adjust=(p.yaw/81.-1.)*surge*(1.-recover)
    hip*=1.+adjust;rib*=1.+adjust;gaze*=1.+.655*adjust
    h=(hip+.65*extra)*RAD
    a.h=h;a.axes=ry(h)
    lean=cue('lean',3.4,p.lean,4.)*RAD
    shift=cue('side',.8*di,1.13*di,-.68*do,True)*RAD
    shift=limit(shift,-.223,.223,.027)
    pitch=lean+.029*extra
    neck_yaw=limit((gaze-hip)*RAD,-.883,.883,.047)
    hip_pitch=.415*pitch-.29*level
    roll=-.325*shift+.009*extra
    ax=limit((rib-hip)*RAD,-.244,.244,.023)
    lookdown=(.15+.311*np.exp(-((u-.159)/.461)**2)+.173*np.exp(-((v-.084)/.446)**2)
              -.086*a.rest+.016*extra)
    r=spine(h,pitch,hip_pitch,twist=ax,hip_roll=roll,shoulders=-.926*shift,
          side=shift,view=lookdown,gaze=neck_yaw,head_roll=-.418*shift+.009*extra)
    r[0]=np.broadcast_to(ID,(len(t),3,3))
    r[5]=soften(r[5],.057*hz)
    a.level=level;a.r=r;a.pitch=pitch;a.lateral=shift;a.wave=extra
def stool_feet(a):
    p=a.p;t=a.t;z=a.zero;u=a.u;v=a.v;hz=a.hz
    di=a.first;do=a.exit
    rad=do*p.yaw*RAD
    per=p.height-p.footbar
    center=.212+.064*(per-.5)
    a.footZ=center
    a.feet=[]
    for s in (-1,1):
        lead=s==di
        near=s==do
        depart=V(do*.411,.0,.127)+mv(ry(rad),V(.109*s,0.,-.038*do*s))
        arrival=V(-di*.334+s*.076,0.,.081-s*di*.039)
        support=V(s*.5*p.width,p.footbar,center+.013*s)
        first0,first1=(-.279,.449) if lead else (.797,1.339)
        last0,last1=(-.434,.213) if near else (.526,1.248)
        go=smoother(u,first0+(.131 if lead else .05),first1+.041);quit=smoother(v,last0-.018,last1-.047)
        rise=smoother(u,first0-(.128 if lead else .022),first1-(.304 if lead else .251))
        down=smoother(v,last0+.262,last1+.061)
        loaded=rise*(1.-down)
        a1=4.*go*(1.-go);a2=4.*quit*(1.-quit)
        position=combine(combine(arrival,support,go),depart,quit)
        # Approach the rest from just outside the crossbar.
        position[:,2]+=a1*(.139 if lead else .107)+a2*(.102 if near else .174)
        position[:,0]+=s*(a1*.026+a2*.016)
        # Roll the unloaded heel on its forefoot. A weight shift onto a
        # high seat still needs a smooth release and level foot at rest.
        press=smoother(u,.264,.78)*(1.-smoother(u,.877,1.234)) if not lead else z
        transfer=smoother(v,.833,1.147)*(1.-smoother(v,1.18,1.55)) if near else z
        tilt=.211*press+.131*transfer-.128*a1+.143*a2
        toe=.052*press+.037*transfer-.087*a1+.079*a2
        yaw0=mix(mix(di*.226+s*.084,.058*s,go),rad+.08*s,quit)
        y,riseZ=rocker(tilt,toe)
        position[:,1]=y+p.footbar*loaded+.084*a1+.069*a2
        position+=mv(ry(yaw0),V(.0,.0,riseZ))
        pole=.607*limit(wrap(yaw0-a.h),-1.11,1.11,.042)+s*(.064+.118*a.level)
        a.feet.append(dict(s=s,ank=position,p=tilt,toe=toe,yaw=yaw0,pole=pole,bar=loaded,on=go,off=quit))
    a.pay=legs_from_anchors(a.root,a.r,a.feet,hz,min_angle=.092,soft=.075,heading=a.h)
def stool_arms(a):
    p=a.p;t=a.t;r=a.r;z=a.zero;u=a.u;v=a.v
    for s in (-1,1):
        lag=(.064*s*a.first+.012*a.life[3])*p.life
        anchor=smoother(u,.382+lag,1.369+lag)*(1.-smoother(v,-.33+lag,.52+lag))
        effect=-a.lateral*s
        load=.5+.15*effect
        sweep=(.64+.25*s*a.first)*np.exp(-((u-.41)/.467)**2)
        recover=(.66-.27*s*a.exit)*np.exp(-((v-.571)/.479)**2)
        upper=ray(-.102+.251*sweep+.187*recover+.078*anchor+.026*a.wave,
                  s*(.198+.159*sweep+.146*recover+.067*a.level)+.212*a.lateral)
        fore=ray(.291+.63*sweep+.583*recover+.579*anchor+.015*a.wave,
                 s*(.105+.141*sweep+.074*recover-.058*anchor))
        arm_vectors(r,s,a.h,upper,fore,.035*anchor,.127*anchor,curl=.247-.058*anchor)
        if p.hands=='loose':continue
        hip=estimate(a.root,r,leg(s));knee=estimate(a.root,r,leg(s)+1)
        direction=unit(knee-hip)
        normal=unit(combine(-EY,unit(cross(mv(a.axes,EX),direction)),.638*anchor))
        along=unit(.211*direction+.789*mv(a.axes,V(-s*.226+z,.0,1.)))
        center=combine(hip,knee,.572+.042*s*a.first+.026*a.wave)-normal*.081
        center+=mv(a.axes,V(s*.017,.006,.0))
        pole=mv(a.axes,V(s*(.531+.126*sweep),-.423+z,-1.))
        push_pose(s,a.root,r,center,normal,along,pole,anchor,anchor*.168,round((a.sit+a.rise)*.5*p.hz),
                  p.hz,straight=.289,soft=.053,caps=(.381,.413,.224))
def stool_scene(a):
    p=a.p;h=p.height;l=p.footbar;f=a.footZ
    part_z=-.124
    parts=[cylinder([0,h-.027,part_z],.203,.054,WOOD,n=40),
           cylinder([0,h-.061,part_z],.198,.016,GOLD,n=40),
           cylinder([0,h-.096,part_z],.142,.067,LEG,n=32),
           cylinder([0,(h-.104)*.5,part_z],.049,h-.104,DEEP,n=24),
           cylinder([0,.022,part_z],.226,.044,LEG,n=40),
           cylinder([0,.052,part_z],.068,.028,GOLD,n=32),
           box([0,l-.028,f+.097],[.358,.056,.118],WOOD),
           box([0,l-.055,f+.097],[.361,.016,.121],BROWN)]
    for s in (-1,1):
        parts.append(box([s*.028,l-.062,(f+.05+part_z)*.5],[.028,.028,f+.068-part_z],DEEP))
    room=flat_room('侧身上高凳',-2.,2.57,4.912);room['blocks'].extend(parts)
    return room
def stool(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Stool(**cfg)
    a=plan_stool(cfg.closed())
    stool_body(a);stool_feet(a);stool_arms(a);a.scene=stool_scene(a)
    x=fixq(from_world(a.root,a.r)[a.keep])
    marks=[('踏上横杆',a.sit+.437*a.lag),('重量落向座面',a.sit+.78*a.lag),('另一脚跟上',a.sit+1.293*a.lag),
           ('侧身看向出口',a.rise-.32*a.outlag),('一脚踩地',a.rise+.224*a.outlag),('离开座面',a.rise+.41*a.outlag),('双脚落稳',a.rise+1.23*a.outlag)]
    a.events=[[n,round(float(q-a.t[a.keep][0]),4)]for n,q in marks if a.t[a.keep][0]<=q<=a.t[a.keep][-1]]
    assert np.isfinite(x).all()
    return (x,a)if debug else x

