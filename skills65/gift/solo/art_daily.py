"""Reading, work, photography and personal routines on the metric rig."""
from art_support import *


def book(w=.29,h=.216,t=.04):
    return [box([0,0,.003],[w,h,t],PINE),box([0,0,-.005],[w-.014,h-.015,t-.006],CREAM),
            box([0,0,-t*.5-.003],[.008,h,.004],OAK)]+[
            box([k*w*.244,h*(.31-.104*i),-.5*t-.003],[w*(.31 if i==5 else .37),.005,.003],BARK)
            for i in range(6) for k in PAIR]


def handset():
    return [box([0,0,0],[.083,.159,.016],INK),box([0,0,-.009],[.072,.135,.004],SKY),
            box([0,.027,-.012],[.058,.045,.002],MILK),disk([-.023,.061,.009],EZ,.012,.006,STEEL)]


def seated(s):
    return np.mean(s.rest,axis=0)-[0,.904,0]


def desk(s,h=.701):
    org=seated(s)
    o=org*1.;o[1]=h
    s.table(h,org[2]+.472,1.15,.51)
    return o


def reading(action,seed,tempo):
    sit=action in ('Broadsheet','DozeOff','TurnPage')
    s=Shot((5.47 if action=='DozeOff' else 4.32)/tempo,seed,seat=sit)
    u=s.u;ph=TAU*u
    a=hold(u,.053,.342,.693,.943)
    if action=='TurnPage':
        o=seated(s)
        flip=wave(u,.24,.687)
        s.body(lean=8+6*a,twist=7-14*flip,roll=2*a)
        r=degrees(51-7*a,-6+11*flip)
        b=s.tool(-1,'Hardback',book(.312),o+V(-.008-.028*flip,1.068+.058*a,.359+.022*a),
                 r,grip=[-.143,-.05,0],close=.64)
        page=s.prop('Page',[box([.074,0,0],[.148,.196,.004],MILK)]+
                    [box([.073,.067-.019*i,-.003],[.104,.004,.002],STEEL)for i in range(6)],
                    b.point([0,0,-.024]),r@ry(PI*flip))
        palm=page.point([.128,.053,0])
        s.hand(1,s.mix(o+V(.226,.947,.248),palm,hold(u,0,.236,.7,1)),axis=EY,
               form='fruit',close=.16+.48*a,r=.026)
        s.eyes(b.point(V(.079-.16*flip,.038,0)),.89)
        s.mark(Catch_corner=.222,Turn=.451,Release=.704)
    elif action=='ShelfSearch':
        sweep=s.C((0,.23),(.27,-.097),(.52,.03),(.703,.287),(.91,.189),(1,.189))
        reach=hold(u,.005,.196,.811,1)
        s.body(.043-.032*reach,.163*sweep,.012,7-10*reach,41*sweep-7,-6*reach)
        s.static([box([0,1.309,.578],[1.13,.034,.287],OAK),
                  box([0,1.637,.578],[1.13,.034,.287],OAK)])
        for i in range(17):
            x=(i-8)*.06;h=.221+.02*(i%4)
            s.static([box([x,1.326+h/2,.56],[.058,h,.196],(BLUE,BARK,RED,JADE,SAND)[i%5]),
                      box([x,1.391,.46],[.041,.026,.007],CREAM)])
        p=V(sweep,1.439+.046*sin(ph*2),.403)
        s.palm(1,s.mix([.23,1.029,.237],p,reach),EY,EZ)
        s.palm(-1,[-.268,1.325,.431],EZ,-EY,on=band(u))
        s.eyes(p,.867,.137);s.mark(Scan=.188,Pause=.493,Find=.879)
    elif action=='CradleBooks':
        slip=wave(u,.203,.386);catch=wave(u,.409,.689)
        b=slip-catch;slant=sin(ph)
        s.body(.027+.124*b,-.04*b,.028*b,5+13*b-9*catch,12-31*catch,4-10*b)
        p=V(.047-.124*b-.076*catch,1.118-.191*b+.041*catch,.331+.069*b-.119*catch)
        r=degrees(5+13*b,-5+16*catch,4+17*b)
        parts=[]
        for i,tone in enumerate((BARK,BLUE,GOLD,PINE,RED)):
            x=.018*sin(4*i)
            parts+=[box([x,.046*(i-2),0],[.281,.044,.195],tone),
                    box([x,.046*(i-2),.01],[.266,.033,.19],CREAM)]
        ob=s.prop('Stack',parts,p,r)
        s.palm(-1,ob.point([-.073,-.113,0]),EZ,EY)
        grip=ob.point([.125,.025,.063])
        s.palm(1,s.mix(V(.246+.064*slant,.989-.081*b,.189+.123*slip),grip,wave(u,.221,.456)),EY,-EX)
        s.eyes(s.mix(p,[.6,1.41,1.84],1.-hold(u,.09,.267,.634,.882)),.792)
        s.mark(Slip=.262,Catch=.421,Hug=.69)
    elif action=='Broadsheet':
        peer=hold(u,.198,.417,.703,.935)
        c=seated(s)+V(-.09*peer,1.273-.218*peer,.361-.028*peer)
        s.body(lean=-5+19*peer,twist=22*peer,roll=-8*peer)
        r=degrees(14+32*peer,11*peer,4+9*peer)
        sheet=[box([0,0,0],[.452,.414,.007],MILK),box([0,.154,.005],[.39,.044,.003],PINE)]
        for i in range(3):
            sheet.extend([box([.138*(i-1),.09-.024*j,.005],[.111,.008,.003],STEEL) for j in range(11)])
        s.two('Newspaper',sheet,c,r,[[-.204,-.06,0],[.204,-.06,0]],axis=EY,normal=None)
        s.eyes(s.mix(c,[1.19,1.284,2.18],hold(u,.14,.35,.742,.921)),.907)
        s.mark(Read=.12,Peek=.41,Resume=.937)
    elif action=='StudyScroll':
        open_=wave(u,.045,.321)
        q=s.C((0,0),(.296,0),(.467,.53),(.586,.53),(.794,1),(1.,.87))
        half=.073+.146*open_-.035*q
        centre=V(-.028+.071*q,1.067+.161*open_+.101*q,.319+.028*q)
        r=degrees(21+9*q,3,-8+12*q)
        s.body(.036-.021*q,.014*q,0,11-12*q,8-13*q,-3+8*q)
        for k in PAIR:
            c=centre+mv(r,EY)*(half*k)[:,None]
            s.tool(k,'Roll '+str(k),[rod([-.189,0,0],[.189,0,0],.016,BARK),
                   rod([-.111,0,0],[.111,0,0],.031,CREAM)],c,r,axis=EX,normal=-EY,grip=[k*.149,0,0])
        s.prop('Parchment',[box([0,0,0],[.218,1,.005],CREAM)]+[
          box([.044*i,0,-.004],[.009,.67,.002],BARK)for i in range(-1,2)],centre,r)
        s.stage.scene['objects'][-1]['stretch']=(2*half).tolist()
        s.eyes(centre+V(0,.082*cos(5*PI*u),0),.91)
        s.mark(Unroll=.234,Advance=.496,Read=.818)
    else:
        o=desk(s)
        sag=s.C((0,0),(.31,.79),(.404,.18),(.56,.35),(.84,1),(1.,.98))
        s.body(lean=14+32*sag,twist=-6*sag,roll=3+9*sag)
        s.static([block(o+[.0,.024,.39],[.346,.045,.239],PINE),
                  box(o+[0,.048,.39],[.324,.009,.221],CREAM),box(o+[0,.052,.39],[.008,.005,.22],BARK)])
        s.palm(1,o+V(.153-.033*sag,.054,.324+.021*sag),EZ,-EY)
        cheek=s.a.at(5)+V(-.093,-.015,.084)
        s.hand(-1,s.mix(o+[-.19,.093,.289],cheek,wave(u,.397,.719)),form='fruit',close=.49)
        s.eyes(o+[.0,-.08,.425],.642+.33*sag)
        s.mark(Nod=.309,Wake=.412,Slump=.848)
    return s.done()


MOVES={'reading':reading}

def stationery(action,seed,tempo):
    s=Shot((4.91 if action=='SortTabs' else 3.91)/tempo,seed,seat=action=='Autograph')
    u=s.u;ph=TAU*u;a=hold(u,.02,.239,.758,.953)
    if action=='Autograph':
        o=desk(s)
        s.static([box(o+[0,.007,.361],[.366,.013,.243],BLUE),box(o+[0,.016,.361],[.341,.006,.217],MILK)])
        q=wave(u,.193,.774)
        t=TAU*q*3.39
        tip=o+V(-.098+.231*q+.027*sin(t),.021+.078*(1-a),.346+.036*cos(t)-.05*wave(u,.64,.8))
        s.body(lean=9+15*a,twist=-16+24*q,roll=4-6*q)
        r=degrees(-22+6*cos(t),0,-18-13*sin(t))
        s.tool(1,'Pen',[rod([0,0,0],[0,.177,0],.008,INK),disk([0,.142,0],EY,.01,.026,GOLD)],
               tip,r,grip=[0,.059,0],r=.026)
        s.palm(-1,o+[-.148,.022,.412],EZ,-EY)
        for i in range(8):
            z=tip[(u>.197+i*.068)&(u<.279+i*.068)]
            z[:,1]=o[1]+.021
            s.prop('Ink '+str(i),line(z[::3],.0028,BLUE),[0,0,0],show=(.26+.068*i)*s.d)
        s.eyes(tip);s.mark(Sign=.232,Flourish=.655,Lift=.815)
    elif action=='BoardGraph':
        s.static([box([.076,1.31,.453],[.905,.59,.032],PINE),
                  box([.076,1.31,.433],[.873,.557,.012],MILK),
                  box([-.245,1.287,.422],[.006,.426,.007],INK),box([.093,1.087,.422],[.679,.006,.007],INK)])
        keys=[(.189,-.193,1.147),(.35,-.062,1.277),(.483,.064,1.203),(.622,.179,1.377),(.72,.248,1.35),(.859,.364,1.514)]
        q=s.C(*keys);w=hold(u,0,.18,.857,1)
        p=V(q[:,0],q[:,1],.420-.106*(1-w))
        s.body(.074*(1-u),-.06+.144*u,.012,13-17*u,-24+41*u,8-13*u)
        s.tool(1,'Marker',[rod([0,0,-.146],[0,0,0],.014,BLUE),rod([0,0,-.145],[0,0,-.113],.016,SUN)],
               p,ID,axis=EZ,grip=[0,0,-.069])
        for i,(k,l) in enumerate(zip(keys,keys[1:])):
            sel=(u>=k[0])&(u<=l[0])
            points=p[sel][::3]
            s.prop('Graph '+str(i),line(points,.006,JADE),[0,0,0],show=(l[0]-.016)*s.d)
        s.eyes(p,.92);s.mark(Start=.187,Dip=.481,End=.859)
    elif action=='InkSeal':
        s.table(.863)
        w=pulse(u,.203,.065)+pulse(u,.611,.056)
        x=s.C((0,.127),(.134,.253),(.281,.253),(.536,-.022),(.698,-.022),(1,.186))
        y=s.C((0,1.038),(.21,.891),(.397,1.168),(.603,.872),(.648,.872),(.813,1.081),(1,1.02))
        z=s.C((0,.309),(.21,.427),(.408,.337),(.601,.396),(.699,.396),(1.,.301))
        s.body(.038+.052*w,.22*x,.03,15+8*w,37*x-13,2*w)
        s.static([box([-.047,.868,.424],[.324,.009,.235],MILK),disk([.253,.876,.427],EY,.066,.027,PLUM)])
        s.palm(-1,[-.167,.876,.377],EZ,-EY)
        p=V(x,y,z)
        s.tool(1,'Seal',[disk([0,.013,0],EY,.04,.026,INK),rod([0,.026,0],[0,.113,0],.021,OAK),
                   bead([0,.112,0],.035,BARK)],p,grip=[0,.072,0])
        s.prop('Mark',[loop([0,0,0],EY,.036,.006,.004,RED)],[-.022,.876,.396],show=.606*s.d)
        s.eyes(p,.781);s.mark(Ink=.21,Press=.614,Check=.849)
    elif action=='PinNotice':
        lift=wave(u,.047,.438);n=wave(u,.756,.958)
        s.static([box([0,1.343,.428],[.99,.665,.036],OAK)])
        s.body(.061-.042*lift,-.054*sin(ph),.019,7-9*lift,-16*sin(ph),4*sin(ph))
        p=V(0,1.023+.369*lift,.291+.103*lift)
        r=degrees(37*(1-lift),0,11*(1-lift))
        card=s.prop('Notice',[box([0,0,0],[.361,.286,.007],CREAM),box([0,.062,-.005],[.268,.046,.004],RED)]+
                   [box([0,-.002-.029*j,-.005],[.227,.009,.003],IRON) for j in range(4)],p,r)
        for k,t in [(-1,.49),(1,.707)]:
            spot=card.point([k*.154,.122,-.008])
            tap=pulse(u,t,.037)
            s.hand(k,spot+V(.078*k*n,-.206*n,-.032+.028*tap-.139*n),EY,form='fruit',close=.67-.51*n)
            s.prop('Tack '+str(k),[bead([0,0,0],.013,RED)],spot,show=t*s.d)
        s.eyes(p+V(-.14*sin(ph),.094,0),.86);s.mark(Lift=.268,Pin_left=.49,Pin_right=.707)
    elif action=='SortTabs':
        s.table(.783)
        s.static([box([0,.859,.467],[.537,.154,.267],PINE),box([0,.884,.329],[.146,.047,.009],GOLD)])
        b=wave(u,.135,.787)
        s.body(.032+.081*a,-.066+.121*b,.029,9+18*a,-14+26*b,-4*sin(ph))
        for j in range(8):
            shift=wave(u,.115+.079*j,.235+.079*j)
            r=degrees(0,0,-18+39*shift)
            p=V(-.12+j*.037-.05*shift,.912+s.zeros,.47)
            s.prop('Folder '+str(j),[box([0,.021,0],[.013,.204,.207],(SAND,BLUE,JADE)[j%3]),
                  box([0,.13,-.042],[.017,.023,.066],MILK)],p,r)
        c=V(-.15+.281*b,1.058+.028*cos(ph*7)*a,.414)
        s.hand(1,c,EY,form='fruit',close=.43+.215*sin(ph*7))
        s.hand(-1,c+V(-.123,-.027-.015*cos(ph*7),.025),EY,form='fruit',close=.31)
        s.eyes(c,.93);s.mark(Search=.176,Separate=.471,Locate=.804)
    else:
        tear=wave(u,.339,.652)
        up=hold(u,.0,.292,.636,1)
        s.body(.019+.036*tear,.04*sin(ph),.012,5+9*up-8*tear,24*tear-14,5*up)
        for k in PAIR:
            p=V(k*(.078+.209*tear),.997+.293*up+.087*k*tear,.291+.06*up-.059*k*tear)
            r=degrees(12-23*k*tear,19*k*tear,-27*k*tear)
            s.tool(k,'Half '+str(k),[box([0,0,0],[.156,.216,.006],MILK),
                   box([0,.002,.004],[.139,.073,.003],SKY)],p,r,grip=[-.017*k,.076,0],close=.835)
        s.eyes(V(0,1.035+.267*up,.305),.78);s.mark(Tension=.277,Tear=.43,Separate=.68)
    return s.done()


MOVES.update(stationery=stationery)

def office(action,seed,tempo):
    sit=action in ('Keyboard','DragMouse','Laptop','DeskCall')
    s=Shot((5.03 if action=='DeskCall' else 4.35)/tempo,seed,seat=sit)
    u=s.u;ph=TAU*u
    if sit:o=desk(s)
    if action in ('Keyboard','DragMouse'):
        mouse=action=='DragMouse'
        for k in (PAIR if mouse else [0]):
            c=o+[k*.19,.261,.583]
            s.static([rod(c-.245*EY,c,.023,IRON),disk(c-.246*EY,EY,.084,.029,STEEL),
                      box(c,[.368,.243,.029],INK),box(c-.016*EZ,[.341,.217,.007],SKY)])
        if mouse:
            x=s.C((0,.08),(.29,.032),(.659,.279),(.815,.299),(1.,.137))
            z=s.C((0,.313),(.24,.418),(.566,.302),(.772,.382),(1.,.33))
            p=o+V(x,.027,z)
            s.static([box(o+[.131,.003,.361],[.414,.006,.272],PINE)])
            s.body(lean=15+6*cos(ph),twist=81*x-12,roll=-14*x)
            s.tool(1,'Mouse',[bead([0,0,0],.043,STEEL,.602),box([0,.016,.032],[.011,.012,.033],COAL)],
                   p,axis=EZ,normal=-EY,form='flat',grip=[0,.023,0])
            s.palm(-1,o+[-.197,.01,.326],EZ,-EY)
            q=o+V((x-.16)*2.11,.242+z-.36,.559)
            s.prop('Selection',[box([0,0,0],[.082,.055,.006],SUN)],q)
            s.eyes(q,.891);s.mark(Select=.27,Drag=.472,Drop=.75)
        else:
            s.static([box(o+[0,.012,.35],[.4,.023,.144],INK)]+[
                box(o+[.029*(j-6),.026,.304+.031*i],[.024,.008,.023],STEEL if j!=12 else GOLD)
                for i in range(4) for j in range(13)])
            enter=pulse(u,.835,.079)
            s.body(lean=11+4.51*sin(ph),twist=6*enter,roll=2*cos(ph))
            for k in PAIR:
                q=ph*(8+k)+k
                p=o+V(.073*k+.033*sin(q*.56)+(.071*enter if k>0 else 0),
                         .049+.016*cos(q),.325+.026*cos(q*.47))
                s.palm(k,p,EZ,-EY,close=.71+.16*cos(q))
            s.eyes(o+V(0,.259-.21*pulse(u,.774,.112),.581),.871)
            s.mark(Type=.167,Return=.836,Review=.947)
    elif action=='Laptop':
        a=wave(u,.172,.624);reach=hold(u,0,.163,.651,.971)
        s.body(lean=8+12*reach+14*a,twist=-8*sin(ph),roll=2*cos(ph))
        hinge=o+[0,.026,.469]
        s.static([box(hinge+[0,-.013,-.122],[.354,.026,.251],INK),
                  box(hinge+[0,.003,-.09],[.276,.006,.127],STEEL)])
        rot=degrees(-90+103*a)
        lid=s.prop('Lid',[box([0,.105,0],[.352,.216,.015],COAL),
             box([0,.105,-.009],[.325,.197,.005],SKY)],hinge,rot)
        s.palm(-1,o+[-.151,.029,.291],EZ,-EY)
        s.hand(1,s.mix(o+[.201,.073,.293],lid.point([.09,.207,0]),reach),EY,-EX,form='fruit',close=.58)
        s.eyes(lid.point([0,.136,0]),.891)
        s.mark(Grip=.153,Open=.427,Read=.819)
    elif action=='DeskCall':
        a=hold(u,.097,.393,.762,.979);ask=hold(u,.383,.549,.634,.765)
        s.body(lean=17-13*a,twist=-19+24*a,roll=7*a)
        base=o+[-.233,.078,.327]
        s.static([box(base+[0,-.041,0],[.21,.074,.189],JADE),box(base+[.052,.002,0],[.067,.011,.124],MILK)])
        s.eyes(s.mix(base,[.68,1.112,1.798],a),.602)
        c=s.mix(base+[-.055,.024,0],s.a.at(5)+[-.127,.001,.072],a)
        rec=s.tool(-1,'Receiver',[rod([0,-.101,0],[0,.101,0],.02,INK)]+
            [disk([.015,.097*k,0],EX,.041,.062,INK)for k in PAIR],
            c,degrees(-64+37*a,-9*a))
        s.rope('Cord',base+[.003,0,.062],rec.point([0,-.111,.013]),.005,COAL)
        s.palm(1,o+V(.157+.111*ask,.014+.246*ask,.302+.113*ask),EZ,-EY)
        s.mark(Lift=.215,Answer=.427,Respond=.601,Hang_up=.972)
    elif action=='CopyPage':
        a=wave(u,.114,.507);press=pulse(u,.77,.042)
        s.body(.027+.062*a+.021*press,.05*sin(ph),.017,13+9*a,-13+23*a,3*cos(ph))
        s.static([box([0,.452,.547],[.823,.904,.572],ICE),box([0,.909,.522],[.523,.021,.403],BLUE),
                  box([0,.925,.494],[.32,.009,.231],MILK),disk([.322,.917,.356],EY,.042,.021,JADE)])
        hinge=V(0,.951,.674)
        lid=s.prop('Cover',[box([0,0,-.195],[.546,.047,.39],STEEL)],hinge,degrees(47*(1-a)))
        s.palm(-1,lid.point([-.128,.024,-.367]),EZ,-EY)
        s.palm(1,V(.291+.03*a,1.124-.107*a-.091*press,.257+.097*a),EZ,-EY)
        s.eyes(V(.3*wave(u,.49,.693),.917,.419),.842)
        s.mark(Close=.334,Press_start=.774)
    else:
        down=wave(u,.28,.731);release=wave(u,.819,1.)
        s.body(.025+.128*down,.026*cos(ph),.039*down,1+16*down,-6*sin(ph))
        y=1.605-.758*down
        s.static([rod([-.643,1.966,.302],[.643,1.966,.302],.054,IRON)])
        s.prop('Screen',[box([0,0,0],[1.148,1,.011],MILK)],V(0,(y+1.966)/2,.302))
        s.stage.scene['objects'][-1]['stretch']=(1.966-y).tolist()
        grip=V(0,y,.302)
        s.prop('Bar',[rod([-.623,0,0],[.623,0,0],.021,INK)],grip)
        for k in PAIR:
            a=hold(u,0,.27,.801,1)
            s.hand(k,s.mix([k*.218,1.038,.189],grip+[k*.176,0,0],a),EX,-EY,close=.53+.41*a)
        s.eyes(grip+V(0,.18+.327*release,0),.738)
        s.mark(Catch=.276,Unroll=.519,Release=.891)
    return s.done()


MOVES.update(office=office)

def camera_body():
    return [box([0,0,0],[.194,.123,.069],INK),disk([0,.0,.064],EZ,.055,.078,IRON),
            disk([0,0,.105],EZ,.047,.011,SKY),box([0,.069,.002],[.087,.026,.048],STEEL),
            disk([.062,.064,0],EY,.013,.011,RED),box([-.016,0,-.036],[.101,.073,.004],BLUE)]


def camera(action,seed,tempo):
    s=Shot(4.44/tempo,seed,stance=.309,stagger=-.182)
    u=s.u;w=hold(u,.032,.347,.751,.979);p=TAU*u
    if action=='SelfPortrait':
        pose=hold(u,.274,.503,.723,.896)
        s.body(.038-.031*w,-.036*pose,.018,5-12*w,-24*w,12*pose)
        c=V(.146+.151*w-.105*pose,1.03+.499*w+.062*pose,.271+.123*w-.041*pose)
        s.tool(1,'Phone',handset(),c,degrees(19-31*w,31*w-11*pose,-19*pose),grip=[0,-.029,0],form='fruit')
        s.palm(-1,s.a.at(5)+[-.158,-.029,.112],EY,EZ,on=hold(u,.18,.469,.694,.954))
        s.eyes(c,.829);s.mark(Frame=.309,Pose=.525,Shutter=.646)
    elif action=='LowShot':
        crouch=hold(u,.046,.43,.767,.974)
        s.body(.029+.327*crouch,.063*crouch,.105*crouch,11+26*crouch,-18+36*u,-7*crouch)
        c=V(-.102+.278*u,1.045-.524*crouch,.342-.004*crouch)
        r=degrees(-18*crouch,27*u-11,4*cos(p))
        s.two('Camera',camera_body(),c,r,[[-.081,0,0],[.081,0,0]],axis=EY,normal=None)
        s.eyes(c,.827);s.mark(Duck=.288,Focus=.57,Expose=.673)
    elif action=='TripodPan':
        pan=s.C((0,-26),(.144,-26),(.606,31),(.717,32),(1,9))
        r=degrees(-11*sin(p),pan)
        s.body(.039,.047*sin(p),.027,13-5*sin(p),-.24*pan,2*cos(p))
        pivot=V(0,1.19,.494)
        for j in range(3):
            ang=j*TAU/3
            s.static([rod(pivot,[.338*cos(ang),0,.509+.327*sin(ang)],.018,IRON)])
        s.static([disk(pivot,EY,.074,.043,BARK)])
        s.prop('Tripod head',[rod([.083,.032,0],[.138,-.087,-.283],.019,INK),
               box([0,.043,0],[.231,.028,.105],STEEL)],pivot,r)
        obj=s.prop('Camera',camera_body(),pivot+mv(r,[0,.119,0]),r)
        s.hand(1,pivot+mv(r,[.131,-.075,-.249]),obj.direction(EZ),-EY,mode='power')
        s.eyes(pivot+mv(r,[0,.164,1.55]),.826);s.mark(Pan=.279,Follow=.586,Center=.916)
    elif action=='InstantPrint':
        lift=wave(u,.409,.741);pull=wave(u,.136,.412)
        s.body(.02,-.053+.091*lift,.018,13-12*lift,-19+39*lift,1+5*lift)
        c=V(-.097-.077*lift,1.124-.169*lift,.312-.074*lift)
        s.tool(-1,'Instant camera',camera_body()+[box([.096,0,0],[.004,.097,.016],STEEL)],
               c,grip=[-.077,-.018,0])
        pos=s.mix(c+V(.059+.138*pull,0,0),V(.19+.051*cos(p*3),1.352+.029*sin(p*4),.311),lift)
        r=degrees(13*lift,-21*lift,13*sin(3*p)*lift)
        s.tool(1,'Print',[box([0,0,0],[.125,.093,.006],MILK),
               box([0,.004,-.004],[.107,.071,.003],SKY)],pos,r,grip=[.051,0,0],form='fruit')
        s.eyes(pos,.89);s.mark(Withdraw=.294,Inspect=.673,Wave_dry=.864)
    elif action=='BounceLight':
        shift=s.C((0,-.031),(.319,-.129),(.706,.147),(.894,.066),(1,.032))
        s.body(.063-.052*w,.28*shift,.029,12-19*w,72*shift,-34*shift)
        c=V(shift,.935+.587*w,.321-.059*w)
        r=degrees(34-48*w,94*shift,9+57*shift)
        parts=[disk([0,0,0],EZ,.307,.015,MILK),loop([0,0,0],EZ,.321,.019,.024,INK)]
        s.two('Reflector',parts,c,r,[[-.262,-.091,0],[.262,-.091,0]],axis=EY,normal=None)
        s.eyes(V(-.743+2*shift,1.68,1.83),.794);s.mark(Raise=.212,Angle=.509,Bounce=.717)
    else:
        zoom=hold(u,.184,.416,.667,.924)
        pan=21*cos(p)-19
        s.body(.023+.035*zoom,.019,0,4+8*zoom,.71*pan,-8+3*zoom)
        s.eyes(V(-.466+.582*cos(p),1.506,.93),.804)
        c=s.a.at(33)+V(.061,.106,.137)
        r=degrees(7*zoom,pan)
        camera=s.prop('Shoulder camera',[box([0,0,0],[.127,.129,.311],INK),
          box([0,.081,-.052],[.064,.047,.129],STEEL),rod([.06,.0,.051],[.098,-.157,.041],.026,JADE),
          disk([0,0,.203],EZ,.061,.124,IRON),disk([0,0,.268],EZ,.053,.014,SKY)],c,r)
        s.hand(1,camera.point([.087,-.103,.049]),EY)
        sleeve=camera.point(V(0,0,.174+.056*zoom))
        s.prop('Focus ring',[loop([0,0,0],EZ,.07,.012,.038,GOLD)],sleeve,r)
        s.hand(-1,sleeve+mv(r,[-.053,-.034,0]),EZ,EY,mode='power')
        s.mark(Focus=.29,Track=.574,Reset=.872)
    return s.done()


MOVES.update(camera=camera)

def face_at(s,p):
    return s.a.at(5)+mv(s.a.r[5],p)


def groom(action,seed,tempo):
    s=Shot((4.96 if action in ('Shave','CombHair') else 4.26)/tempo,seed)
    u=s.u;ph=TAU*u
    a=hold(u,.012,.24,.798,.98)
    if action=='BrushTeeth':
        n=sin(ph*8)*a
        s.body(.028+.024*a,.019*cos(ph),.027,4+14*a,-8+12*u,3*cos(ph))
        s.eyes([0,1.522,.856],.757)
        c=s.mix([.222,1.024,.245],face_at(s,V(.096+.041*n,-.016+.009*cos(2*ph),.189)),a)
        s.tool(1,'Toothbrush',[rod([.044,0,.013],[-.128,0,-.046],.009,JADE),
                 box([-.111,0,-.069],[.043,.016,.041],MILK)],c,axis=EX,normal=-EY,mode='power')
        s.tool(-1,'Rinse cup',vessel(.046,.126,SKY),V(-.186,1.009+.117*a,.289+.019*cos(ph)),form='vessel')
        s.mark(Brush=.24,Change_side=.571,Pause=.882)
    elif action=='Shave':
        q=ph*3.35;stroke=cos(q)
        s.body(.015,.022*cos(ph),.022,6-16*a,-14*a,-5*a)
        s.eyes([-.21,1.751,.902],.639)
        c=s.mix([.212,1.064,.236],face_at(s,V(.056+.031*sin(q),-.114+.049*stroke,.171+.013*sin(q))),a)
        s.tool(1,'Shaver',[disk([0,-.012,0],EY,.028,.134,BLUE),disk([0,.052,0],EY,.034,.033,INK),
              box([0,.076,0],[.081,.023,.047],STEEL)],c,degrees(-28+7*stroke,27*a,14*a),pole=V(.975,-.49,.019),mode='power')
        s.palm(-1,face_at(s,[-.086,-.066,.167]),EY,EX,on=hold(u,0,.277,.759,.989))
        s.mark(Tip_chin=.192,Shave=.484,Lower=.912)
    elif action=='LipColor':
        mirror=hold(u,0,.242,.849,1)
        apply=hold(u,.217,.447,.711,.926)
        m=V(-.187+.092*mirror,1.019+.366*mirror,.254+.128*mirror)
        s.body(.018,-.029*mirror,0,11*apply,-12*mirror,5*apply)
        s.eyes(m,.801)
        s.tool(-1,'Compact',[disk([0,0,0],EZ,.085,.021,GOLD),disk([0,0,-.013],EZ,.074,.008,ICE),
                rod([0,-.128,0],[0,-.064,0],.011,GOLD)],m,degrees(14,-22),grip=[0,-.102,0])
        z=face_at(s,V(.037+.026*sin(ph*4),-.067,.149))
        s.tool(1,'Lip color',[disk([0,0,0],EY,.014,.062,PLUM),disk([0,.045,0],EY,.012,.032,RED)],
               s.mix([.207,.954,.249],z,apply),degrees(-27,0,27),r=.026)
        s.mark(Check=.233,Apply=.467,Inspect=.802)
    elif action=='CombHair':
        comb=s.C((0,.0),(.225,1),(.461,.23),(.61,.93),(.857,.07),(1,0))
        reset=pulse(u,.129,.074)+pulse(u,.536,.059)
        s.body(.018,.034*a,.021,3+8*a,-17*a-4*comb,-12*a)
        s.eyes([-.49,1.292,.863],.769)
        c=face_at(s,V(.264+.119*reset,-.319+.433*comb,.035+.104*reset))
        parts=[box([-.042,.009,0],[.242,.027,.018],PEACH)]+[
              box([-.029-.014*j,-.023,0],[.008,.052,.014],GOLD) for j in range(10)]
        s.tool(1,'Comb',parts,c,degrees(7,0,-12+19*comb),axis=EX,normal=-EY,mode='power')
        s.mark(Top=.22,Draw=.397,Reset=.561,Ends=.853)
    elif action=='BlowDry':
        shift=sin(3*ph)*a
        s.body(.034,.038*cos(ph),.027,7+9*a,14*sin(ph),11*a)
        s.eyes([-.471,1.407,1.286],.627)
        p=face_at(s,V(.344+.026*shift,-.182+.202*a+.07*shift,.109+.098*cos(ph)*a))
        r=degrees(17*shift,-17*shift,-11+13*shift)
        tool=[rod([0,-.066,0],[0,.102,0],.023,CREAM),disk([0,.108,0],EX,.057,.134,BLUE),
            disk([-.107,.108,0],EX,.033,.095,SKY),loop([.071,.108,0],EX,.054,.009,.017,INK)]
        h=s.tool(1,'Hairdryer',tool,p,r)
        s.hand(-1,face_at(s,V(-.149,-.052+.061*cos(ph*2),.117)),EY,form='fruit',close=.31,on=band(u,.292,.733))
        s.mark(Raise=.214,Direct_air=.462,Lift_hair=.72)
    else:
        sniff=hold(u,.461,.683,.775,.997)
        spray=pulse(u,.319,.058)
        s.body(.026,-.028*a,.024,6+15*sniff,-12*sniff,4*sniff)
        p=s.mix(V(-.15+.156*a,1.024+.164*a,.294),s.a.at(5)+[.013,-.053,.138],sniff)
        s.hand(-1,p,EX,-EY,form='fruit',close=.338)
        wrist=s.a.at(9)
        c=s.mix([.24,1.021,.232],wrist+V(.189,.058-.021*spray,.016),hold(u,.019,.241,.397,.593))
        s.tool(1,'Perfume',[bead([0,0,0],.045,SKY,1.21),disk([0,.057,0],EY,.017,.037,GOLD),
              rod([0,.067,0],[-.031,.067,0],.009,IRON)],c,degrees(0,0,19*a),form='vessel')
        for i in range(4):
            m=wave(u,.289,.378)
            s.prop('Mist '+str(i),[bead([0,0,0],.006,MILK)],
                   s.mix(c+[-.051,.051,0],wrist+[0,.034,.021*i-.019],m),show=.29*s.d,hide=.383*s.d)
        s.eyes(wrist,.762);s.mark(Spray=.31,Smell=.705)
    return s.done()


MOVES.update(groom=groom)

def wear(action,seed,tempo):
    s=Shot(3.96/tempo,seed)
    u=s.u;p=TAU*u
    a=hold(u,.059,.36,.707,.954)
    if action=='SunHat':
        raise_=wave(u,.037,.422);put=wave(u,.387,.676)
        s.body(.018+.044*put,.022*sin(p),.023,9+11*put,-9+15*u,2*cos(p))
        s.eyes([0,1.586,.684],.494)
        c=s.mix(V(0,1.114+.540*raise_,.318-.161*raise_),face_at(s,[0,.146,.01]),put)
        r=degrees(-14*(1-raise_)+5*put,0,5*sin(p))
        hat=s.prop('Sun hat',[disk([0,0,0],EY,.227,.013,SAND),turn_part([0,0,0],
            [[0,.143],[.072,.136],[.122,.105],[.133,0]],CREAM),disk([0,.022,0],EY,.145,.028,PLUM)],c,r)
        for k in PAIR:
            grip=hat.point([k*.192,0,.048])
            s.hand(k,s.mix(grip,[k*.297,1.131,.196],wave(u,.764,1)),EY,form='fruit',close=.48,
                   pole=V(k*.94,-.286,-.113))
        s.mark(Raise=.28,Seat_brim=.646,Release=.84)
    elif action=='TimeCheck':
        s.body(.036,.042*a,.024,3+15*a,-19*a,3*a)
        c=V(-.244+.332*a,.911+.285*a,.121+.169*a)
        s.hand(-1,c,EY,form='fruit',close=.337,pole=V(-.95,-.487,-.115))
        wrist=s.a.at(9);axis=unit(wrist-s.a.at(8))
        r=along(axis)@ry(-.794+.637*a)
        s.prop('Watch',[loop([0,0,0],EY,.036,.011,.028,BARK),disk([0,0,.037],EZ,.029,.012,GOLD),
               disk([0,0,.045],EZ,.023,.006,MILK),rod([0,0,.049],[.012,.015,.049],.003,INK)],
               wrist-.035*axis,r)
        s.eyes(s.mix([0,1.517,1.374],wrist,hold(u,.091,.338,.764,.95)),.904)
        s.mark(Lift=.227,Read=.471,Lower=.822)
    elif action=='ZipUp':
        pull=wave(u,.218,.736);start=wave(u,0,.197);end=wave(u,.791,1)
        s.body(.037-.019*pull,0,.016,15-22*pull,7-12*pull,2*cos(p))
        base=s.a.at(1)+mv(s.a.r[1],[0,.036,.131])
        top=s.a.at(4)+mv(s.a.r[4],[0,-.037,.128])
        zip_=s.mix(base,top,pull)
        for k in PAIR:s.rope('Trim '+str(k),base+[k*.019,0,0],top+[k*.021,0,0],.007,PINE)
        s.prop('Slider',[box([0,0,0],[.031,.041,.016],IRON),loop([0,0,.025],EY,.023,.008,.012,GOLD)],zip_)
        s.hand(-1,base+[-.072,0,.029],EY,form='fruit',close=.54)
        s.hand(1,s.mix([.236,1.039,.159],zip_+[.024,0,.054],start-end),EY,form='fruit',close=.712,
               pole=V(.941,-.542,-.093))
        s.eyes(s.mix(zip_,[0,1.587,1.812],pull),.661)
        s.mark(Engage=.19,Slide=.481,Close=.738)
    elif action=='Necktie':
        snug=wave(u,.319,.618)
        s.body(.022,.037*sin(p),.017,4-11*a,-7*cos(p),5*a)
        s.eyes([0,1.467,.878],.713)
        collar=s.a.at(4)+[0,-.041,.122]
        knot=collar+V(.047*sin(p)*(1-snug),-.126+.119*snug,.046-.035*snug)
        hem=s.a.at(1)+V(-.114+.111*snug,.103+.023*sin(p),.163)
        s.prop('Tie',[box([0,0,0],[.051,1,.016],PLUM),box([0,-.32,.012],[.043,.023,.008],GOLD)],
               (knot+hem)/2,along(knot-hem))
        s.stage.scene['objects'][-1]['stretch']=length(knot-hem).tolist()
        s.prop('Knot',[bead([0,0,0],.037,PLUM)],knot)
        for k in PAIR:s.rope('Collar '+str(k),collar+[.081*k,.044,-.072],knot,.014,PLUM)
        s.hand(1,knot+[.028,0,.026],EY,form='fruit',on=band(u,.236,.736),pole=V(.971,-.43,.12))
        s.hand(-1,hem+[-.035,.024,.026],EY,form='fruit',on=band(u,.161,.81))
        s.mark(Straighten=.241,Tighten=.485,Release=.831)
    elif action=='Shades':
        lower=hold(u,.252,.424,.665,.829)
        s.body(.031,.06*lower,.022,4+19*lower,26*lower,-8*lower)
        s.eyes(V(.746*lower,1.448+.191*lower,1.27),.79)
        parts=[rod([-.081,0,0],[.081,0,0],.006,IRON)]
        for k in PAIR:
            parts.extend([disk([k*.048,0,0],EZ,.044,.009,DARK),loop([k*.048,0,0],EZ,.046,.005,.011,GOLD),
                          rod([k*.092,0,0],[k*.104,.021,-.126],.005,COAL)])
        ob=s.prop('Sunglasses',parts,face_at(s,V(0,.038-.042*lower,.124+.013*lower)),
                  s.a.r[5]@degrees(15*lower))
        p=s.mix([.217,1.008,.216],ob.point([.119,.0,.021]),hold(u,0,.23,.838,1))
        s.hand(1,p,EY,form='fruit',close=.397,pole=V(.961,-.25,-.129))
        s.mark(Touch=.226,Peer=.544,Reset=.856)
    else:
        pass_=wave(u,.226,.508);tug=wave(u,.55,.746)
        s.body(.032+.049*pass_-.044*tug,-.038*tug,.024,13+11*pass_-20*tug,-17*pass_+29*tug,3*cos(p))
        o=s.a.root+V(0,.065,.126)
        s.prop('Buckle',[loop([0,0,0],EZ,.047,.008,.021,GOLD)],o)
        tail=o+V(.166-.227*pass_-.142*tug,.049-.082*pass_+.043*tug,.085-.068*pass_)
        s.rope('Belt',o,tail,.016,BARK)
        s.hand(-1,s.mix(o+[-.081,0,.018],tail,wave(u,.313,.529)),EY,form='fruit',close=.73)
        s.hand(1,s.mix(tail,o+[.097,.032,.019],wave(u,.396,.591)),EY,form='fruit',close=.674)
        s.eyes(o,.618);s.mark(Thread=.372,Pull=.651,Secure=.864)
    return s.done()


MOVES.update(wear=wear)
