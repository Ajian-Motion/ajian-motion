"""Plant care and harvest on the Ajian motion rig. Y is up. The geometry
of each work surface, cutting edge and growing tip is shared with the pose.
"""
from art_support import *
from art_perform import Cue,make_gesture


def _leaf(center,direction,tone=LEAF,r=.024,aspect=2.14):
    axis=unit(np.asarray(direction,float))
    return bead(center,r,tone,aspect,9,along(axis,EX if abs(axis[2])>.88 else EZ))


def _sprig(h=.13):
    p=[rod([0,0,0],[0,h,0],.004,PINE)]
    for k in PAIR:
        p.append(_leaf([.027*k,.53*h+.018*k,.008],[k,.38,.26],LEAF if k<0 else MOSS,.019))
    p.append(_leaf([0,h,0],[.26,1.,.19],LIME,.016))
    return p


def _bed(s,x=0.,z=.51,y=.738,width=.81,depth=.347):
    s.static([box([x,y-.028,z],[width,.046,depth],BARK)])
    for k in PAIR:
        s.static([box([x,y-.079,z+k*depth*.5],[width+.018,.195,.024],OAK),
                  box([x+k*width*.5,y-.079,z],[.025,.195,depth],SAND)])
        for h in PAIR:
            s.static([box([x+k*(width*.5-.054),(y-.16)*.5,z+h*(depth*.5-.048)],
                          [.052,y-.16,.052],PINE)])


def _basket(s,x,y,z,r=.142):
    s.static([cylinder([x,y-.02,z],r-.018,.034,BARK),
              turn_part([x,y,z],[[-.005,r-.025],[.13,r],[.127,r-.013],[-.005,r-.037]],OAK),
              loop([x,y+.124,z],EY,r+.006,.017,.018,SAND)])
    for j in range(10):
        a=TAU*j/10
        p=V(x,y,z)+(r-.018)*V(cos(a),0,sin(a))
        s.static([rod(p,p+V(.022*cos(a),.122,.022*sin(a)),.006,SAND,8)])


def _hedge(s):
    u=s.u
    beats=(.239,.487,.749)
    cut=sum(pulse(u,t,.065) for t in beats)
    x=s.C((0,-.141),(.19,-.145),(.273,-.145),(.422,0),
          (.543,0),(.686,.145),(.809,.145),(1,.073))
    rest=1.-hold(u,.018,.153,.821,.998)
    s.tilt(.018+.021*cut,x*.286,.019,
           8+4*cut-6*rest,74*x,-3*cut-9*x)
    s.static([box([0,.349,.771],[1.135,.698,.376],PINE),
              box([0,.785,.777],[1.176,.248,.469],LEAF)])
    for i in range(12):
        s.static([bead([-.541+.098*i,.885+.019*cos(3*i),.687+.081*sin(6*i)],
                       .117,LEAF if i%3 else MOSS,.846,10),
                  bead([-.531+.098*i,.836+.022*cos(2*i),.865],
                       .109,MOSS if i%4 else LEAF,.954,10),
                  _leaf([-.512+.092*i,.793+.012*sin(i),1.004],
                        [.3*(-1)**i,1.,.4],MOSS,.034)])
    center=V(x,1.043+.084*rest+.014*(1-cut),.54-.116*rest)
    angle=32-31*cut
    for k in PAIR:
        # The arms are crossed about one bolt. Opposite blades share the cut.
        r=degrees(0,-k*angle,0)
        handle=[rod([0,0,.024],[k*.119,0,-.177],.014,IRON),
                rod([k*.119,0,-.166],[k*.14,0,-.315],.023,BARK),
                rod([k*.119,0,-.166],[k*.125,0,-.205],.024,GOLD),
                plank([0,k*.005,0],[-k*.003,k*.005,.302],.029,.009,STEEL)]
        if k==1:handle.extend([disk([0,0,0],EY,.039,.024,INK),disk([0,.015,0],EY,.018,.011,GOLD)])
        s.prop('Shears '+str(k),handle,center,r)
        grip=center+mv(r,[k*.131,0,-.248])
        s.hand(k,grip,mv(r,[-k*.021,0,.149]),-EY,mode='power',r=.023,name='Handle')
    for j,beat in enumerate(beats):
        tip=V((-.145,0,.145)[j],1.043,.698)
        s.static([rod(tip-.156*EY,tip,.007,MOSS)])
        t=np.clip(s.t-beat*s.d,0,.224)
        s.prop('Clipping '+str(j+1),_sprig(.11+.014*j),
               tip+V(.25*t, -.057*(t/.224)**2,.51*t),degrees(t*393,16*j,-t*134))
    s.eyes(V(x+.061,1.042,.7),.89,.182)
    s.mark(Align=.115,First_cut=beats[0],Middle_cut=beats[1],Final_cut=beats[2],Check=.917)


def _apple():
    return [bead([0,0,0],.054,RED,.953,16),rod([0,.03,0],[.009,.074,0],.005,BARK),
            _leaf([.028,.061,0],[1,.23,0],LEAF,.013)]


def _orchard(s):
    u=s.u
    stretch=hold(u,.033,.291,.449,.763)
    branch=hold(u,.059,.267,.543,.839)
    lower=hold(u,.464,.79,.836,.995)
    s.tilt(.024*(1-stretch)+.069*lower,.034*stretch+.047*lower,.029*lower,
           4-11*stretch+17*lower,-12*stretch+13*lower,-4*stretch-7*lower)
    s.static([rod([-.527,0,.663],[-.411,1.83,.624],.075,BARK),
              rod([-.454,1.42,.63],[-.157,1.811,.397],.038,BARK),
              rod([-.159,1.808,.393],[.459,1.764,.286],.022,BARK),
              rod([-.159,1.805,.389],[-.203,1.351,.291],.011,MOSS)])
    for i in range(8):
        s.static([bead([-.481+.131*i,1.888+.042*sin(i*2),.452+.052*cos(i)],
                       .16,LEAF if i%3 else MOSS,.693,10)])
    start=V(.139,1.656,.274)
    s.static([rod([.153,1.782,.339],start+[.009,.063,0],.005,BARK)])
    for point in [[-.312,1.703,.407],[.382,1.677,.337]]:
        s.stage.put(_apple(),point)
        s.static([rod(np.asarray(point)+[.009,.064,0],np.asarray(point)+[.037,.158,.031],.009,BARK)])
    for j in range(6):
        s.static([_leaf([-.199+(-1)**j*.044,1.559+.043*j,.329],
                       [(-1)**j,.26,.13],LEAF if j%2 else MOSS,.026)])
    _basket(s,.257,.842,.354)
    s.static([box([.257,.788,.354],[.281,.046,.287],PINE),
              cylinder([.257,.383,.354],.089,.766,BARK)])
    s.hand(-1,[-.199,1.46,.313],EY,EX,on=branch,mode='power',r=.02,name='Bough')
    p=s.path((0,.212,1.024,.217),(.187,.241,1.467,.281),
             (.299,*start),(.403,*start),(.468,.163,1.634,.226),
             (.57,.282,1.388,.26),(.687,.275,1.12,.371),
             (.803,.257,.898,.354),(.868,.257,.898,.354),(1,.239,1.006,.237))
    release=wave(u,.789,.863)
    grip=wave(u,.254,.342)*(1.-release)
    r=degrees(-8*stretch,64*wave(u,.335,.471),-11*wave(u,.363,.479))
    center=s.hand(1,p,mv(r,EY),-EX,form='fruit',close=.95*grip,r=.046,
                  name='Apple',on=hold(u,.023,.197,.888,.999))
    s.a.contacts[1].touch=grip
    carried=hold(u,.246,.341,.808,.856)
    rest=s.mix(start,[.257,.898,.354],wave(u,.481,.75))
    s.prop('Apple',_apple(),s.mix(rest,center,carried),r)
    s.eyes(s.mix(start,[.257,.884,.389],wave(u,.414,.677)),.934,.098)
    s.mark(Choose=.137,Grip=.335,Twist=.412,Detach=.471,Set_down=.803,Release=.861)


def _hive(s):
    u=s.u
    grip=hold(u,.088,.178,.837,.923)
    lift=hold(u,.213,.417,.604,.823)
    glance=hold(u,.361,.502,.531,.674)
    s.tilt(.076-.067*lift,.036*sin(TAU*u),.031*(1-lift),
           17-17*lift+6*glance,-6+12*glance,-5*glance)
    s.static([box([0,.293,.452],[.522,.573,.385],SAND),
              box([0,.577,.452],[.54,.039,.395],OAK),
              box([0,.615,.461],[.416,.014,.253],BARK)])
    for k in PAIR:
        s.static([box([k*.246,.747,.454],[.027,.29,.353],OAK),
                  box([0,.747,.455+k*.163],[.48,.29,.029],GOLD),
                  box([0,.454,.452+k*.197],[.166,.03,.015],INK)])
    for j in range(3):
        s.static([box([0,.902,.449+.055*j],[.472,.041,.04],SAND)])
    frame=[box([0,0,0],[.471,.034,.035],BARK),
           box([0,-.126,0],[.326,.213,.013],GOLD),
           box([0,-.245,0],[.36,.024,.026],OAK)]
    for k in PAIR:
        frame.append(box([k*.169,-.126,0],[.021,.226,.026],OAK))
    for i in range(7):
        for j in range(4):
            p=[(i-3)*.043+.01*(j%2),-.052-.049*j,0]
            frame.append(disk(p,EZ,.024,.022,CREAM if (i+2*j)%3 else PEACH,6))
            frame.append(disk(p,EZ,.017,.025,GOLD,6))
    c=V(.033*sin(TAU*u)*glance,.916+.498*lift,.376-.053*glance)
    r=degrees(23*glance,-18*glance,8*glance)
    s.prop('Comb frame',frame,c,r)
    for k in PAIR:
        p=c+mv(r,[.202*k,0,0])
        s.hand(k,p,mv(r,EX),-EY,mode='power',r=.022,
               on=hold(u,.019,.174,.835,.981),close=grip,name='Top bar')
    for j in range(2):
        step=TAU*(u*(1.83+j*.437)+.347*j)
        insect=[bead([0,0,0],.011,INK,1.69,8,degrees(90)),
                disk([0,0,0],EZ,.012,.009,SUN,8)]
        for k in PAIR:insect.append(_leaf([k*.013,.009,0],[k,.4,.15],MILK,.006,2.27))
        s.prop('Bee '+str(j+1),insect,
               V((.336+.068*cos(step))*(2*j-1),1.13+.095*sin(2*step),.453+.135*sin(step)),
               degrees(13*cos(step),step/RAD))
    s.eyes(c+V(.205*sin(2*PI*u)*lift,-.113,0),.91)
    s.mark(Grip=.178,Lift_clear=.392,Turn_to_light=.526,Align=.707,Replace=.827)


def _sow(s):
    u=s.u
    at=(.261,.485,.711)
    shake=sum(pulse(u,t,.048)for t in at)
    tip=hold(u,.026,.206,.748,.983)
    x=s.C((0,.068),(.188,-.087),(.317,-.087),(.421,.039),
          (.538,.039),(.65,.165),(.776,.165),(1,.216))
    s.tilt(.039+.017*shake,-.041+.34*x,.014,11+6*tip+2*shake,52*x-4,-2.4*tip)
    s.table(.769,.497,.872,.427)
    s.static([box([0,.795,.463],[.562,.044,.319],IRON)])
    for j in range(4):
        for k in range(2):
            p=V(-.213+j*.126,.841,.416+.125*k)
            s.static([box(p,[.119,.065,.119],PINE),box(p+[0,.033,0],[.109,.005,.109],BARK),
                      disk(p+[0,.036,0],EY,.021,.003,INK,12)])
    packet=[box([0,0,0],[.082,.176,.029],CREAM),box([0,-.023,.016],[.079,.082,.007],JADE),
            box([0,.069,0],[.088,.013,.033],GOLD),_leaf([0,-.021,.022],[1,.73,.01],LIME,.014)]
    p=V(x,1.092-.021*tip-.031*shake,.224+.106*tip)
    r=degrees(18+69*tip+26*shake,0,-6*(1-tip))
    ob=s.tool(1,'Seed packet',packet,p,r,axis=EY,r=.03,mode='power')
    s.palm(-1,[-.233,.878,.352],EZ,-EY,on=hold(u,.021,.209,.794,.96),
           name='Tray rim',solver='plane')
    for j,beat in enumerate(at):
        i=int(round(beat*(s.n-1)))
        origin=ob.point([0,.09,0])[i]
        target=V(-.087+j*.126,.884,.416)
        t=np.maximum(0.,s.t-s.t[i])
        q=np.minimum(1,t/np.sqrt((origin[1]-target[1])/4.905))
        pos=s.mix(origin,target,q)+V(0,(origin[1]-target[1])*q*(1-q),0)
        s.prop('Seed '+str(j+1),[bead([0,0,0],.009,SAND,.75,8)],pos,show=s.t[i])
    s.eyes(V(x,.879,.423),.912)
    s.mark(Tilt=.175,First_seed=at[0],Second_seed=at[1],Third_seed=at[2],Level=.94)


def _tie(s):
    u=s.u
    twist=hold(u,.122,.296,.355,.53)
    loop_=hold(u,.311,.518,.569,.777)
    pull=hold(u,.547,.721,.774,.889)
    let_go=wave(u,.766,.923)
    s.tilt(.021+.018*twist-.014*pull,-.024*twist+.019*loop_,.022*pull,
           5+8*twist+6*loop_-9*pull,-8*twist+11*loop_,3*twist-4*loop_)
    s.static([rod([.024,0,.411],[.024,1.738,.411],.022,OAK),
              rod([-.624,.906,.447],[.57,.906,.447],.019,SAND),
              rod([-.624,1.581,.447],[.57,1.581,.447],.019,SAND)])
    for k in PAIR:
        s.static([rod([k*.581,0,.456],[k*.581,1.719,.456],.024,OAK)])
    vine=[[-.066,.018,.395],[-.104,.667,.396],[-.021,.941,.377],
          [-.048,1.237,.378],[-.074,1.411,.359],[-.034,1.666,.398]]
    s.static(line(vine,.012,LEAF))
    for i in range(8):
        k=(-1)**i
        y=.513+.117*i if i<6 else 1.433+.096*(i-6)
        s.static([_leaf([-.064+k*.066,y,.38],[k,.55,.1],LEAF if i%3 else MOSS,.043)])
    for i in range(7):
        s.static([bead([-.203+.024*cos(i*2),1.453-.022*i,.379+.018*sin(i*2)],
                       .028,PURPLE,1.1,9)])
    s.static([rod([-.195,1.466,.381],[-.052,1.519,.364],.006,PINE)])
    knot=V(-.017,1.233,.343)
    s.static([loop([-.017,1.233,.397],EY,.073,.007,.008,CREAM)])
    for k in PAIR:
        anchor=knot+V(.012*k,.003*k,0.)
        p=V(-.017+k*(.179-.203*twist-.118*loop_+.15*twist*loop_+.079*pull),
            1.201+.046*twist+.055*loop_+k*(.027+.051*twist-.09*loop_),
            .253+.043*twist+.021*loop_+.036*pull-.032*k*twist)
        hand=s.hand(k,p,EY,-k*EX,form='fruit',r=.026,
                    close=.81*(1.-let_go),on=1.-wave(u,.818,.994),name='Jute end')
        s.a.contacts[k].touch=1.-let_go
        tail=anchor+V(k*.109,-.173,-.032)
        end=s.mix(hand,tail,let_go)
        s.rope('Twine '+str(k),anchor,end,.0055,CREAM)
    s.prop('Knot',[bead([0,0,0],.016,SAND,1.2,10)],knot,show=.569*s.d)
    s.eyes(knot,.825)
    s.mark(Cross=.301,Tuck=.517,Pull_tight=.715,Let_go=.841)


def _radish():
    body=[turn_part([0,0,0],[[-.239,0],[-.163,.017],[-.116,.04],[-.088,.051],
                [-.055,.052],[-.034,.044],[-.026,.0]],MILK,detail=14),
          bead([0,-.058,0],.054,RED,.959,14)]
    for j in range(6):
        a=TAU*j/6
        v=V(cos(a),1.37+.5*sin(2*a),sin(a))
        body+=[rod([0,-.033,0],v*.077,.006,LEAF),
               _leaf(v*.102,v,LEAF if j%2 else LIME,.032,2.24)]
    return body


def _pull(s):
    u=s.u
    strain=hold(u,.041,.322,.369,.524)
    recoil=pulse(u,.527,.095)
    shake=sin(5*TAU*(u-.619))*hold(u,.517,.658,.808,.938)
    press=hold(u,.027,.243,.386,.503)
    s.tilt(.027+.134*strain+.014*shake,-.031*strain+.034*recoil,
           .045*strain+.03*recoil,7+23*strain-14*recoil,8*strain-17*recoil,4*strain-5*shake)
    _bed(s,z=.497,y=.686,width=.89,depth=.33)
    start=V(.129,.739,.391)
    for x in (-.329,-.139,.323):
        s.stage.put(_radish(),[x,.727,.504])
    s.palm(-1,[-.206,.706,.334],EZ,-EY,solver='plane',on=press,name='Planter edge')
    pull=wave(u,.365,.551)
    close=wave(u,.142,.279)
    p=start+V(.085*pull+.059*shake,.024*strain-.023*pulse(u,.337,.052)
              +.479*pull+.119*recoil-.127*wave(u,.77,.996),
              -.137*pull+.09*wave(u,.596,.841))
    r=degrees(-6*strain+19*recoil+4*shake,0,-13*recoil-19*shake)
    pos=s.hand(1,p,mv(r,EY),-EX,r=.024,close=close,
               mode='power',on=wave(u,.024,.224),name='Leaf stems')
    s.a.contacts[1].touch=close
    origin=s.mix(start,pos,close)
    s.prop('Radish',_radish(),origin,r)
    s.prop('Root hole',[disk([0,0,0],EY,.049,.005,INK)],[.129,.684,.391],show=.458*s.d)
    for j in range(5):
        i=int((.495+.037*j)*(s.n-1))
        p=origin[i]+mv(r[i],V(.011*cos(5*j),-.165,.016*sin(5*j)))
        t=np.maximum(0,s.t-s.t[i])
        floor=.671
        q=np.clip(t/np.sqrt(max(.01,p[1]-floor)/4.905),0.,1.)
        pt=s.mix(p,V(.115+.116*sin(j*2),floor,.473+.097*cos(j)),q)
        pt[:,1]+=(p[1]-floor)*q*(1.-q)
        s.prop('Soil '+str(j+1),[bead([0,0,0],.012,BARK,.82,7)],pt,show=s.t[i],hide=s.t[i]+.44)
    s.eyes(origin-.099*EY,.891,.131)
    s.mark(Grip=.276,Pull=.393,Clear=.473,Shake_off_soil=.712,Inspect=.913)


def _corn(s):
    u=s.u
    reach=hold(u,.053,.259,.645,.923)
    peel=wave(u,.283,.713)
    strain=pulse(u,.446,.109)
    s.tilt(.023+.025*strain,-.036*reach+.036*strain,.019,5+8*reach-5*strain,
           -8+16*strain,4*reach-6*strain)
    cob=[rod([0,-.053,0],[0,.052,0],.021,LEAF),
         bead([0,.144,0],.04,SUN,2.95,14)]
    for j in range(9):
        y=.064+.02*j
        cob.append(disk([0,y,0],EY,.04-.003*(max(j-6,0)),.014,CREAM if j%2 else GOLD,11))
    for k in PAIR:
        cob.append(_leaf([-.03,.125,k*.024],[-.16,1,.08*k],LEAF,.025,4.285))
    p=V(-.097-.035*strain+.041*peel,1.001+.069*reach+.049*peel,.301+.047*strain)
    r=degrees(17-16*reach,6-16*peel,-15+19*strain+6*peel)
    ear=s.tool(-1,'Ear of corn',cob,p,r,r=.026,mode='power')
    hinge=ear.point([.025,.036,0])
    angle=-6-147*peel
    leaf=r@degrees(0,0,angle)
    husk=[_leaf([0,.104,0],[0,1,0],LIME,.035,3.31),
          rod([0,0,0],[0,.216,0],.006,MOSS)]
    s.prop('Husk',husk,hinge,leaf)
    goal=hinge+mv(leaf,[.005,.181,0.])
    s.hand(1,goal,mv(r,EY),-EX+.317*EZ,form='fruit',r=.026,name='Husk tip',
           on=hold(u,.01,.216,.772,.994),close=hold(u,.126,.274,.711,.811))
    s.eyes(s.mix(goal,ear.point([0,.165,0]),wave(u,.589,.835)),.786)
    s.mark(Find_edge=.168,Pinch=.271,Peel=.436,Fold_back=.713,Check_kernels=.866)


def _winnow(s):
    u=s.u
    tosses=(.317,.659)
    load=sum(pulse(u,t-.086,.067)for t in tosses)
    catch=sum(pulse(u,t+.104,.067)for t in tosses)
    toss=sum(pulse(u,t+.021,.036)for t in tosses)
    s.tilt(.018+.057*load+.029*catch-.015*toss,.019*sin(TAU*u),
           .012+.015*load,6+7*load-8*toss+3*catch,6*sin(TAU*u),1.5*load)
    tray=[turn_part([0,0,0],[[-.023,0],[-.023,.159],[.009,.223],[.023,.223],
           [.02,.203],[-.011,.151],[-.011,0]],SAND,detail=22),
          loop([0,.02,0],EY,.225,.018,.014,BARK),
          bead([0,-.006,0],.147,GOLD,.158,18)]
    c=V(.018*sin(TAU*u),1.017-.116*load+.21*toss-.061*catch,.31-.034*load+.046*toss)
    r=degrees(-8*load+6*toss,0,2*sin(TAU*u))
    s.prop('Winnowing tray',tray,c,r)
    for k in PAIR:
        target=c+mv(r,[.196*k,-.011,0])
        s.palm(k,target,mv(r,EZ-.61*k*EX),mv(r,EY),solver='plane',name='Woven rim')
        make_gesture(k,s.a,'bend',1.)
    for j in range(12):
        a=TAU*j/12
        orbit=V((.115-.031*(j%3))*cos(a),.013,.074*sin(a))
        p=c+mv(r,orbit)
        for beat in tosses:
            i=int(round((beat-.009)*(s.n-1)))
            t=np.maximum(0,s.t-s.t[i])
            vy=np.clip((p[i+1,1]-p[i-1,1])*HZ*.5+.55+.13*cos(3*j),1.32,2.93)
            high=p[i,1]+vy*t-4.905*t*t
            air=np.where(s.t>=s.t[i],np.maximum(0.,high-p[:,1]),0.)
            p+=V(.06*air*sin(a),air,.15*air)
        s.prop('Grain cluster '+str(j+1),[bead([0,0,0],.013,GOLD,.76,8),
               bead([.019,.006,.008],.009,SUN,.83,8)],p)
    for j in range(4):
        i=int(round((tosses[j%2]-.013)*(s.n-1)))
        t=np.maximum(0,s.t-s.t[i])
        pos=c[i]+V(.071+.72*t,.012+1.76*t-2.73*t*t,.038+.145*t+.021*sin(16*t+j))
        s.prop('Chaff '+str(j+1),[_leaf([0,0,0],[1,.23,0],CREAM,.009)],
               pos,degrees(t*333,j*37.,t*735),show=s.t[i],hide=s.t[i]+.93)
    s.eyes(c+V(0,.042+.274*toss,.04),.803)
    s.mark(Dip=.214,First_toss=.305,Catch=.424,Second_toss=.647,Settle=.847)


def _straw():
    parts=[]
    for j in range(7):
        a=TAU*j/7
        v=V(.043*cos(a),.16+.041*sin(2*a),.041*sin(a))
        parts.extend([rod([.024*cos(a),-.22,.025*sin(a)],v,.005,GOLD,7),
                      _leaf(v+.03*EY,[.15*cos(a),1,.15*sin(a)],SUN,.017,3.1)])
    return parts


def _harvest(s):
    u=s.u
    down=hold(u,.025,.311,.539,.829)
    swing=hold(u,.201,.351,.568,.866)
    draw=hold(u,.318,.529,.61,.85)
    lift=wave(u,.493,.874)
    s.tilt(.019+.171*down,-.039*down+.033*swing,.077*down,
           3+24*down,-14*down+23*swing-19*draw,5*down-9*swing)
    stalk=V(-.097,.868,.423)
    for j in range(7):
        a=TAU*j/7
        p=stalk+[.024*cos(a),-.22,.025*sin(a)]
        s.static([rod([p[0],.018,p[2]],p,.007,GOLD,7)])
    for x,z in ((-.303,.571),(-.181,.693),(.083,.742),(.314,.691),(.471,.664)):
        s.static([rod([x,0,z],[x,.874,z],.019,OAK,8)])
        s.stage.put(_straw(),[x,.884,z])
    grip=wave(u,.11,.258)
    p=stalk+V(-.126*lift,.279*lift,.016*draw-.156*lift)
    r=degrees(11*lift,0,39*lift)
    grasp=s.hand(-1,p,mv(r,EY),EX,r=.026,mode='power',
                 on=wave(u,.018,.221),close=grip,name='Stalks')
    s.a.contacts[-1].touch=grip
    s.prop('Sheaf',_straw(),s.mix(stalk,grasp,grip),r)
    blade=[[0,0,.113],[-.008,0,.188],[-.036,0,.259],[-.094,0,.309],
           [-.19,0,.334],[-.258,0,.309],[-.305,0,.249]]
    parts=[rod([0,0,-.106],[0,0,.137],.021,BARK),
           rod([0,0,.082],[0,0,.143],.024,IRON)]
    parts.extend(plank(a,b,.043-.004*i,.011,STEEL)for i,(a,b) in enumerate(zip(blade,blade[1:])))
    center=s.path((0,.271,.917,.128),(.226,.296,.744,.237),
                  (.326,.258,.682,.262),(.46,.174,.648,.131),
                  (.559,.091,.651,.128),(.707,.281,.827,.153),(1,.319,.934,.147))
    rot=degrees(4-4*swing,17-20*swing+38*lift,-3+3*down)
    s.tool(1,'Sickle',parts,center,rot,axis=EZ,normal=-EY,mode='power',r=.023)
    s.eyes(s.mix(stalk-.176*EY,p+.093*EY,wave(u,.495,.779)),.879)
    s.mark(Gather=.253,Set_blade=.331,Slice=.451,Draw_back=.56,Lift_sheaf=.83)


def _pot(s,x,y,z,r=.15,h=.179):
    s.static([turn_part([x,y,z],[[-h,0],[-h,.693*r],[-.026,r*.986],[-.023,1.073*r],
                   [0,1.073*r],[0,r*.899],[-.046,r*.881],[-.047,.0]],CLAY),
              loop([x,y-.017,z],EY,1.082*r,.012,.018,SAND),
              cylinder([x,y-.018,z],r*.918,.018,BARK)])


def _cutting(s):
    u=s.u
    plant=hold(u,.104,.411,.537,.816)
    firm=hold(u,.473,.684,.829,.978)
    press=pulse(u,.713,.048)+.74*pulse(u,.829,.057)
    s.tilt(.027+.032*plant+.047*firm+.012*press,-.028+.032*plant,.018,
           6+11*plant+16*firm+2*press,-9+13*plant+6*firm,3-5*firm)
    s.table(.762,.524,.919,.494)
    _pot(s,0,.941,.437)
    _pot(s,-.312,.889,.615,.096,.127)
    s.stage.put(_sprig(.164),[-.312,.875,.615])
    stem=[rod([0,-.145,0],[0,.166,0],.006,PINE)]
    for j in range(4):
        k=(-1)**j
        stem.append(_leaf([k*.046,.076+.032*j,0],[k,.45,.03],LEAF if k>0 else LIME,.025,2.37))
    p=s.path((0,.178,1.141,.23),(.182,.074,1.218,.354),
             (.303,.002,1.127,.44),(.442,0,1.017,.437),(.592,0,1.017,.437))
    r=degrees(9*(1-plant),0,16*(1-wave(u,.066,.286)))
    inserted=wave(u,.432,.504)
    loose=wave(u,.449,.583)
    hand=s.mix(p,V(.093,.974-.013*press,.408),wave(u,.505,.699))+V(.048,.068,0)*sin(PI*wave(u,.494,.689))[:,None]
    g=s.hand(1,hand,EY,-EX,form='fruit',r=.026,close=.825-.611*loose,
             on=1.-wave(u,.854,.998),name='Cutting')
    s.prop('Cutting',stem,s.mix(g,[0,1.017,.437],inserted),r)
    left=s.mix([-.142,.942,.407],V(-.083,.964-.011*press,.421),firm)
    s.palm(-1,left,EZ+.31*EX,-EY,on=hold(u,.027,.211,.856,.99),name='Pot rim')
    make_gesture(-1,s.a,'bend',firm)
    s.eyes(V(.091*(1-plant),1.042-.13*plant+.227*wave(u,.798,.991),.444),.886)
    s.mark(Centre=.265,Plant=.439,Let_go=.548,Press_soil=.713,Firm_again=.829)


def _lens(s):
    u=s.u
    near=hold(u,.072,.337,.765,.973)
    tilt=hold(u,.308,.497,.572,.768)
    slide=sin(2*PI*u)*near
    s.tilt(.026+.045*near,-.041*near,.011,5+14*near+5*tilt,
           -7*near+8*slide,6*near-8*tilt)
    _bed(s,x=-.086,z=.562,y=.638,width=.717,depth=.329)
    s.static([rod([-.125,.631,.541],[-.137,1.103,.448],.011,PINE)])
    for j in range(4):
        k=(-1)**j
        s.static([_leaf([-.13+k*.081,.72+.088*j,.52],[k,.44,.02],LEAF if k<0 else MOSS,.047,2.14)])
    for x in (-.329,.128):
        s.stage.put(_sprig(.198),[x,.636,.584])
    r=degrees(-31-24*tilt,12,6+10*tilt)
    joint=V(-.137,1.1,.448)
    leaf=[bead([.109,0,0],.107,LEAF,.126,14),
          rod([0,.014,0],[.231,.014,0],.004,PINE),
          bead([.125,.027,.016],.021,RED,.71,10),
          bead([.109,.031,.026],.012,INK,.77,9)]
    for k in PAIR:
        leaf.append(bead([.13,.039,.016+k*.01],.004,COAL,1,7))
        for i in range(3):
            leaf.append(rod([.062+i*.043,.012,0],[.1+i*.041,.009,.065*k],.002,LIME,6))
    ob=s.prop('Leaf and ladybird',leaf,joint,r)
    under=ob.point([.052,-.019,.002])
    s.palm(-1,under,EX+.24*EZ,mv(r,EY),on=near,name='Leaf underside')
    make_gesture(-1,s.a,'bend',near)
    bug=ob.point([.125,.029,.016])
    axis=unit(V(.721,-.789,.58))
    glass=[loop([0,0,0],EZ,.086,.009,.017,INK),
           loop([0,0,0],EZ,.077,.003,.012,SKY),
           rod([.054,-.066,0],axis*.119,.01,IRON),
           rod(axis*.112,axis*.229,.015,BARK),
           rod(axis*.106,axis*.13,.017,GOLD)]
    lens=s.mix(s.at([.125,1.193,.277]),bug+V(.022+.026*slide,.088+.026*tilt,-.106),near)
    s.tool(1,'Magnifier',glass,lens,degrees(32+9*tilt,-9,3+4*slide),
           grip=.171*axis,axis=-axis,mode='power',r=.024)
    s.eyes(bug,.881);s.mark(Lift_leaf=.262,Focus=.366,Tilt=.578,Inspect=.703,Lower=.868)


def _blind(s):
    u=s.u
    rise=wave(u,.179,.74)
    engage=hold(u,.033,.177,.753,.982)
    set_=pulse(u,.75,.046)
    s.tilt(.051*(1-rise)+.011*set_+.016*(1-engage),.019*sin(TAU*u),.013,
           9-16*rise+13*wave(u,.786,.996),4*sin(TAU*u),-2.4*rise)
    _bed(s,z=.693,y=.725,width=.866,depth=.364)
    for j in range(5):
        s.stage.put(_sprig(.18+.037*cos(j*2)),[-.326+j*.163,.714,.656])
    for k in PAIR:
        s.static([rod([.426*k,0,.401],[.426*k,1.811,.401],.023,PINE),
                  rod([.426*k,1.556,.401],[.384*k,1.556,.228],.017,OAK),
                  rod([.384*k,1.556,.228],[.384*k,1.586,.206],.012,BARK)])
    s.static([rod([-.465,1.754,.401],[.465,1.754,.401],.03,BARK)])
    center=V(0,.947+.656*rise-.01*set_,.359-.127*rise-.039*sin(PI*rise))
    top=V(0,1.743,.392)
    panel=[box([0,j/16.,0],[.723,.027,.013],SAND if j%3 else OAK)
           for j in range(-8,9)]
    for j in range(-2,3):
        panel.append(box([j*.166,0,-.008],[.008,1,.005],MOSS))
    s.prop('Reed shade',panel,(center+top)*.5,along(top-center))
    s.stage.scene['objects'][-1]['stretch']=length(top-center).round(6).tolist()
    roller=[rod([-.395,0,0],[.395,0,0],.019,OAK),
            rod([-.333,0,0],[.333,0,0],.035,SAND),
            rod([-.33,.028,.012],[.33,.028,.012],.012,LEAF)]
    for k in PAIR:
        roller.append(rod([k*.19,0,0],[k*.284,0,0],.039,PINE))
        s.hand(k,center+EX*k*.235,EX,-EZ,mode='power',r=.038,on=engage,
               close=hold(u,.085,.176,.747,.862),name='Roller')
    s.prop('Roller',roller,center,xyz(16.*rise,0,0))
    s.eyes(s.mix(center,[.084,.92,.688],wave(u,.724,.941)),.81)
    s.mark(Grip=.172,Roll=.413,Hook=.745,Look_inside=.907)


def garden(action,seed,tempo):
    program={
        'HedgeShears':(_hedge,4.77,.276,-.104),
        'AppleReach':(_orchard,5.14,.263,-.102),
        'HiveFrame':(_hive,5.63,.27,-.084),
        'SowTray':(_sow,4.51,.251,-.122),
        'TrellisTie':(_tie,4.29,.255,-.116),
        'PullRadish':(_pull,4.74,.291,-.126),
        'HuskCorn':(_corn,4.36,.235,-.087),
        'WinnowGrain':(_winnow,4.81,.276,-.151),
        'SickleHarvest':(_harvest,5.06,.294,-.139),
        'PlantCutting':(_cutting,4.78,.261,-.118),
        'InspectLeaf':(_lens,4.97,.246,-.128),
        'RollShade':(_blind,4.67,.248,-.106),
    }
    fn,seconds,width,stagger=program[action]
    s=Cue(seconds,seed,tempo,stance=width,stagger=stagger)
    fn(s)
    return s.done()


MOVES={'garden':garden}
