"""Three original neighborhood activities with independent prop timing."""
from art_support import *

def paint(seed,tempo):
    s=Shot(6.24/tempo,seed,.255,-.113)
    u=s.u
    rim=(.738,.459,.236)
    for k in PAIR:
        s.static([rod([.082+k*.238,.01,.533],[.082+k*.092,1.659,.546],.02,rim)])
    s.static([rod([.07,.02,.887],[.084,1.45,.559],.018,BARK),
              box([.08,1.23,.518],[.676,.594,.042],OAK),
              box([.08,.93,.484],[.739,.032,.103],BARK),
              box([.08,1.23,.491],[.623,.552,.017],MILK),
              box([.08,1.229,.479],[.562,.467,.009],[.852,.875,.795]),
              box([.08,1.059,.469],[.561,.114,.005],[.474,.694,.69])])
    for j in range(32):
        x=(j-15.5)*.0174
        hill=.073+.12*np.exp(-((x+.16)/.081)**2)+.025*sin(21*x)
        s.static([box([.08+x,1.078+.5*hill,.469],[.01792,hill,.007],JADE)])
    for j in range(6):
        s.static([box([.09+.083*sin(9*j),1.015+.009*j,.46],[.067+.058*cos(j),.004,.003],CREAM)])
    w=wave(u,.307,.696);a=hold(u,.12,.295,.72,.857)
    tilt=hold(u,.022,.105,.162,.261)
    s.body(.041+.04*tilt-.023*a,-.041+.087*a,.014,9+9*tilt-5*a,-19-11*tilt+27*a,-4+6*a)
    c=V(-.211+.023*tilt,1.037+.04*tilt,.290+.065*tilt)
    pan=s.tool(-1,'Palette',[disk([0,0,0],EY,.129,.019,OAK)]+[
        bead([.071*cos(b),.015,.071*sin(b)],.022,col,.35) for b,col in enumerate([RED,JADE,BLUE,MILK,SUN])],
        c,degrees(-11,2,-5),grip=[-.079,-.013,0],axis=EZ,normal=EY,form='flat',solver='offset',close=.28)
    r=.061
    phi=TAU*w+.62
    point=V(.208+r*cos(phi),1.321+r*sin(phi),.467+0*u)
    tip=s.mix(s.mix(V(.106,1.18,.364),pan.point([.071,.02,0]),tilt),point,a)
    ang=degrees(81.-8.*cos(phi)+66*tilt,0.,-15.)
    brush=[rod([0,-.154,0],[0,-.018,0],.008,BARK),rod([0,-.065,0],[0,-.023,0],.009,GOLD),
           rod([0,-.024,0],[0,0,0],.0095,RED)]
    s.tool(1,'Brush',brush,tip,ang,grip=[0,-.106,0],axis=EY,normal=V(-1,-.45,0),
           solver='offset',mode='swivel',follow_hand=.75)
    for i in range(24):
        p=.62+i*TAU/24
        pts=[[.208+r*cos(x),1.321+r*sin(x),.467] for x in [p,p+TAU/24]]
        when=np.interp((i+.5)/24,w,u)
        s.prop('Stroke '+str(i),line(pts,.0092,CLAY),[0,0,0],show=when*s.d)
    s.eyes(s.mix(tip,[.2,1.32,.463],wave(u,.60,.72)),.91)
    s.mark(Dip=.12,First_stroke=.308,Sun=.695,Inspect=.92)
    return s.done()

def post(seed,tempo):
    s=Shot(4.33/tempo,seed,.23,-.074)
    u=s.u
    s.static([disk([.101,.042,.551],EY,.209,.08,INK),
              disk([.101,.454,.551],EY,.054,.86,PINE),
              box([.10,.927,.554],[.478,.329,.276],PINE),
              box([.10,1.243,.554],[.478,.173,.276],PINE),
              box([.10,1.339,.555],[.521,.043,.305],JADE),
              box([.10,1.125,.484],[.467,.076,.012],INK),
              box([.10,1.091,.40],[.315,.016,.057],GOLD)])
    for k in PAIR:s.static([box([.10+k*.197,1.123,.552],[.081,.070,.277],PINE)])
    s.static([box([.10,.94,.406],[.133,.083,.009],MILK)])
    s.static(line([[.04,.977,.397],[.1,.934,.397],[.16,.977,.397]],.004,CLAY))
    up=wave(u,.159,.367);push=wave(u,.34,.629);drop=wave(u,.602,.84)
    hold_=hold(u,.15,.482,.679,.934)
    s.body(.036+.026*hold_,.051*hold_,.018-.043*hold_,8+15*hold_,5-16*push+18*drop,-6*hold_)
    c=V(.025+.07*up,1.045+.078*up-.178*drop,.239+.049*up+.238*push+.038*drop)
    rot=degrees(-43*(1-up)+52*drop,6*(1-up),-6*(1-up))
    letter=s.prop('Letter',[box([0,0,0],[.227,.01,.13],MILK),
        box([.086,.007,.036],[.033,.004,.032],CLAY),
        box([0,.007,0],[.076,.002,.006],DARK),
        box([0,.007,-.019],[.076,.002,.005],DARK)],
        c,rot,hide=.705*s.d)
    p=letter.point([.062,0,-.048])
    clear=wave(u,.506,.697)
    out=wave(u,.683,.983)
    p=s.mix(p,V(.157,1.125,.383),clear)
    s.palm(1,s.mix(p,[.243,.929,.143],out),forward=V(-.04,.03,.973),normal=-EY,close=.17+.28*(1.-out),solver='offset')
    off=wave(u,.13,.319)
    s.palm(-1,s.mix(letter.point([-.085,-.013,-.018]),V(-.147,.975-.048*drop,.199),off),
       forward=EZ,normal=EY,on=1.-wave(u,.30,.56),solver='offset')
    s.eyes(s.mix(c,[.1,1.125,.41],wave(u,.073,.316)),.94)
    s.mark(Read=.08,Align=.342,Post=.553,Release=.635)
    return s.done()

def kite(seed,tempo):
    s=Shot(6.38/tempo,seed,.297,-.205)
    u=s.u
    tug=pulse(u,.353,.067)+.72*pulse(u,.7,.08)
    reach=hold(u,.03,.27,.774,.992)
    wind=sin(u*TAU*1.15)
    s.body(.068+.056*tug,-.044*wind,.022+.052*tug,4.-9.*reach+8*tug,9+22*wind,3.*wind)
    reel=V(-.138+.049*wind,1.042+.098*reach-.075*tug,.227+.023*wind)
    handle=s.tool(-1,'Spool',[rod([-.102,0,0],[.11,0,0],.015,OAK),
          disk([.024,0,0],EX,.039,.106,CREAM)]+[disk([.024+i*.056,0,0],EX,.056,.014,RED) for i in PAIR],
          reel,degrees(0,3,9),grip=[-.077,0,0],axis=EX,normal=V(.34,-.79,-.5))
    hand=V(.206+.064*wind,1.14+.253*reach-.121*tug,.277+.007*reach-.067*tug)
    guide=s.hand(1,hand,axis=V(.05,.76,.53),inward=V(-1,-.2,.1),form='shaft',r=.018,close=.84,solver='offset',mode='power')
    center=V(.259+.466*sin(TAU*(.97*u-.06)),1.775+.544*wave(u,.0,.445)+.1*sin(TAU*1.93*u),.835+.253*reach)
    corners=[[0,.24,0],[.174,.023,0],[0,-.225,0],[-.174,.023,0],[0,.24,0]]
    sails=line(corners,.008,BARK)+[rod(corners[0],corners[2],.009,GOLD)]
    for i in range(17):
        th=(i-8)/8.55
        sails+=[box([.171*th,.015,.004],[.021,.449*(1.-abs(th)),.003],RED if i<8 else SUN)]
    kite=s.prop('Kite',sails,center,degrees(-16,10.,-21*wind))
    s.rope('Line in',handle.point([.025,.036,0]),guide,.003,INK)
    s.rope('Line out',guide,kite.point([0,0,-.01]),.003,INK)
    end=kite.point(corners[2])
    for n in range(3):
        nxt=end+V(-.038*wind+.033*sin(TAU*(u*2.75-n*.15)),-.055,.017)
        s.rope('Tail '+str(n),end,nxt,.007,CLAY if n%2 else PINE)
        end=nxt
    s.eyes(center,.965)
    s.mark(Line_out=.18,Tug=.35,Catch_wind=.57,Steer=.7)
    return s.done()

def porch(action,seed,tempo):
    return {'PaintSky':paint,'PostLetter':post,'FlyKite':kite}[action](seed,tempo)
MOVES={'porch':porch}
