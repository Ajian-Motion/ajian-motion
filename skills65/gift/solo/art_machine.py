"""Work powered by coupled hands, levers, eccentrics and articulated jigs."""
from art_support import *


def post(s,x,h,z=.54,w=.08,tone=IRON):
    s.static([box([x,h*.5,z],[w,h,w],tone),box([x,.025,z],[w+.13,.05,w+.16],INK)])


def spindle(r,depth,tone):
    parts=[loop([0,0,0],EZ,r+.013,.026,depth,tone,n=36),
           disk([0,0,0],EZ,.046,depth+.027,IRON),disk([0,0,-depth*.6],EZ,.025,.027,GOLD)]
    for a in np.arange(3)*PI/3:
        d=V(cos(a),sin(a),0.)*r
        parts.append(rod(-d,d,.012,tone))
    return parts


def timber(s,w=.37,h=.84,x=0.,z=.465):
    s.table(h-.055,.522,1.,.61)
    s.static([box([x,h-.0275,z],[w,.055,.453],OAK),
              box([x,h-.028,z-.227],[w,.046,.005],SAND)])


def mark_path(s,name,pts,u0,u1,color,r=.004):
    # Leave a permanent scribe mark between each pair of samples.
    for j in range(len(pts)-1):
        steps=np.linspace(0.,1.,101)
        t=np.interp((j+1.)/(len(pts)-1),wave(steps,0.,1.),steps)
        s.prop(name+str(j),[rod(pts[j],pts[j+1],r,color,7)],V(0,0,0),
               show=s.d*(u0+(u1-u0)*t))


def drives(action,seed,tempo):
    s=Shot((5.21 if action=='Switchboard' else 4.35)/tempo,seed,.305,-.155)
    u=s.u
    if action=='Handwheel':
        pivot=V(.0,1.215,.341)
        post(s,0.,1.73,.535,.095,PINE)
        s.static([disk([0,1.215,.46],EZ,.093,.129,JADE),disk([0,1.215,.399],EZ,.039,.112,STEEL)])
        k=s.C((0,0),(.16,-.1),(.405,.47),(.525,.438),(.795,1.),(.927,.968),(1,.97))
        a=-.542+1.21*k
        rot=xyz(z=a)
        s.body(.034+.039*(1-k),-.033+.071*k,.025,7.-6.*k,7.-17.*k,-4.+9.*k)
        rim=spindle(.183,.034,RED)+[bead([0,.186,-.002],.023,CREAM)]
        wheel=s.prop('Valve',rim,pivot,rot)
        for i in PAIR:
            gr=wheel.point([i*.183,0,0])
            s.hand(i,gr,wheel.direction(EY),wheel.direction(-i*EX)+.22*EZ,r=.022)
        s.eyes(pivot,.865)
        s.mark(Brace=.136,Break_free=.367,Tighten=.756,Seat=.918)
    elif action=='CrankMill':
        s.table(.78)
        c=V(.088,1.035,.356)
        a=TAU*s.C((0,0),(.095,.094),(.38,1.03),(.775,2.196),(.975,2.54),(1,2.54))
        turn=ry(a)
        s.body(.04-.016*cos(a),.029*cos(a),.013,8.+4.*sin(a),-7.+10.*sin(a),2.*cos(a))
        s.static([disk([.088,.841,.356],EY,.204,.122,BARK),disk([.088,.9,.356],EY,.19,.025,OAK),
                  box([-.148,.858,.356],[.144,.137,.09],OAK)])
        mill=[disk([0,-.085,0],EY,.175,.067,STEEL),disk([0,-.039,0],EY,.035,.082,IRON),
              rod([0,0,0],[.133,0,0],.014,INK),rod([.133,0,0],[.133,.155,0],.02,OAK),
              bead([.133,.154,0],.024,SUN)]
        for a0 in np.arange(8)*TAU/8:
            mill.append(rod([0,-.05,0],[.166*cos(a0),-.05,.166*sin(a0)],.005,IRON))
        wheel=s.prop('Millstone',mill,c,turn)
        knob=wheel.point([.133,.082,0.])
        s.hand(1,knob,EY,-EX)
        s.palm(-1,[-.172,.927,.353],EZ,-EY)
        s.eyes(c-.051*EY,.83)
        s.mark(Start=.083,Wind=.357,Coast=.906)
    elif action=='SignalLever':
        h=s.C((0,0),(.15,.023),(.342,.137),(.639,.941),(.748,1.),(.828,.967),(1,.965))
        a=degrees(21.-53.*h)
        s.body(.089-.069*h,.062-.098*h,.011+.069*h,24.-28.*h,-22.+39.*h,6.-8.*h)
        post(s,.18,.692,.349,.127)
        s.static([disk([.18,.696,.349],EX,.122,.168,JADE)])
        pivot=V(.18,.696,.349)
        lever=s.prop('Points lever',[rod([0,0,0],[0,.59,0],.018,STEEL),rod([-.166,.58,0],[.166,.58,0],.025,BARK),
                     disk([0,0,0],EX,.065,.19,GOLD)],pivot,a)
        s.hand(1,lever.point([.055,.58,0]),EX,-EY)
        post(s,-.293,1.115,.349,.051)
        s.hand(-1,[-.293,1.025,.349],EY,EX)
        s.rope('Switch linkage',pivot+mv(a,EY*.117),V(.18,.693,1.12-.1*h),.014,IRON)
        s.eyes(s.mix(pivot+.46*EY,[.74,1.4,2.1],wave(u,.595,.964)),.79)
        s.mark(Unlock=.13,Pull=.519,Notch=.761,Check=.91)
    elif action=='PinchCutter':
        k=hold(u,.18,.414,.695,.952)
        j=wave(u,.447,.615)
        up=hold(u,.026,.268,.604,.904)
        c=V(0,1.069+.132*up-.028*j,.515+.039*up-.054*j)
        s.body(.028+.064*k,.021-.036*k,.031*k,7.+9.*k,-3.+8.*up,-3.*up)
        for i in PAIR:
            a=ry(-i*(.77-.517*k))
            arm=s.prop('Cutting jaw '+str(i),[rod([0,0,-.021],[0,0,-.331],.014,RED),
                    rod([0,0,-.222],[0,0,-.349],.021,INK),
                    box([0,0,.046],[.025,.034,.098],IRON),box([.013*i,0,.089],[.026,.036,.031],STEEL)],
                    c+i*.012*EY,a)
            s.hand(i,arm.point([0,0,-.251]),arm.direction(EZ),-EY,mode='power')
        s.prop('Pin',[disk([0,0,0],EY,.026,.066,GOLD)],c)
        for m in range(9):
            p=V(.021*(m-6)*j if m>=6 else 0.,1.554-m*.061-(1.517-m*.061)*j*j if m>=6 else 1.554-m*.061,.637)
            s.prop('Chain '+str(m),[loop([0,0,0],EX if m%2==0 else EZ,.035,.009,.012,STEEL)],p)
        s.static([box([0,1.622,.637],[.274,.064,.053],OAK)])
        post(s,-.135,1.633,.637,.047)
        s.eyes([0,1.18,.637],.845)
        s.mark(Aim=.166,Squeeze=.347,Sever=.472,Open=.774)
    elif action=='PressDrill':
        p=s.C((0,.04),(.12,0.),(.311,.448),(.523,1.),(.619,.793),(.736,.991),(.963,.06),(1,.038))
        s.body(.056+.076*p,.044*p,.03*p,11.+9.*p,-7.-6.*p,1.-6.*p)
        s.table(.791)
        s.static([disk([0,1.083,.638],EY,.04,.579,STEEL),box([0,1.322,.515],[.262,.167,.339],PINE),
                  box([0,.816,.445],[.397,.05,.178],OAK),disk([0,.863,.432],EY,.062,.038,GOLD)])
        pivot=V(.177,1.31,.432)
        handle=s.prop('Drill feed',[disk([0,0,0],EX,.068,.145,IRON),rod([0,0,0],[0,0,-.203],.013,STEEL),
                    rod([0,0,-.192],[.101,0,-.192],.019,RED)],pivot,degrees(52.-115.*p))
        s.hand(1,handle.point([.058,0,-.192]),EX,-EY)
        s.palm(-1,[-.136,.844,.377],EZ,-EY)
        s.prop('Drill',[disk([0,.217,0],EY,.036,.269,IRON),disk([0,.112,0],EY,.047,.074,STEEL),
               rod([0,.081,0],[0,0,0],.011,INK),box([.031,.123,0],[.036,.016,.019],MILK)],
               V(0,.992-.122*p,.432),ry(TAU*9.*u))
        s.eyes([0,.89,.432],.91)
        s.mark(Align=.112,Feed=.326,Peck=.563,Return=.869)
    elif action=='Switchboard':
        post(s,0.,1.38,.505,.113)
        s.static([box([0,1.183,.451],[.705,.589,.079],PINE),
                  box([0,1.192,.409],[.658,.53,.015],IRON)])
        k=wave(u,.182,.314)
        q=wave(u,.423,.569)
        p=pulse(u,.816,.055)
        s.body(.032+.042*q-.038*p,.052*sin(TAU*(u-.25)),.011,7.-5.*p,-15.+30.*q-22.*p,4.*cos(TAU*u))
        for i,w in ((-1,k),(1,q)):
            center=V(.183*i,1.18-.063*i,.373)
            s.static([box(center,[.112,.198,.067],INK)])
            rod0=s.prop('Toggle '+str(i),[rod([0,0,0],[0,0,-.089],.017,STEEL),bead([0,0,-.09],.029,CLAY)],center,degrees(-47+94.*w))
            at=rod0.point([0,0,-.09])
            if i==1:
                m=wave(u,.594,.79)
                at=s.mix(at,V(.021,1.37,.302+.059*p),m)+V(.053*sin(m*PI),0,-.067*sin(m*PI))
                s.hand(1,at,EY,-EX,form='fruit',close=.81-.48*m,on=band(u,.377,.88,.19))
            else:s.hand(-1,at,EY,EX,form='fruit',on=band(u,.143,.346,.155))
        s.prop('Reset',[disk([0,0,0],EZ,.039,.054,SUN)],V(.021,1.37,.372+.022*p))
        s.prop('Pilot lamp',[bead([0,0,0],.025,LIME)],[.204,1.37,.392],show=.818*s.d)
        s.eyes(V(-.183+.366*wave(u,.231,.414)-.163*wave(u,.559,.768),1.25-.115*q+.232*wave(u,.56,.771),.407),.843)
        s.mark(Left=.252,Right=.501,Reset=.817)
    else:
        post(s,.0,1.113,.59,.118)
        s.static([box([0,1.094,.505],[.252,.073,.239],PINE),box([0,.748,.468],[.418,.111,.337],IRON),
                  disk([0,.867,.404],EY,.088,.13,CLAY)])
        p=s.C((0,.015),(.176,0),(.467,.61),(.545,.588),(.772,1.),(.831,.951),(1,.953))
        a=ry(-.778+1.58*p)
        s.body(.032+.044*p,.035-.085*p,.023,5.+7.*p,-29.+55.*p,-3.+8.*p)
        press=s.prop('Screw',[rod([-.31,0,0],[.31,0,0],.019,INK),rod([0,0,0],[0,-.295,0],.023,STEEL),
                  bead([-.31,0,0],.039,GOLD),bead([.31,0,0],.039,GOLD),
                  disk([0,-.297,0],EY,.083,.031,IRON)],V(0,1.309-.063*p,.372),a)
        for i in PAIR:s.hand(i,press.point([i*.218,0,0]),press.direction(EX),-EY)
        s.eyes([0,1.045,.39],.79)
        s.mark(Windup=.162,Drive=.391,Lock=.796)
    return s.done()


MOVES={'drives':drives}

def woodshop(action,seed,tempo):
    seated=action=='Drawknife'
    s=Shot((4.91 if action in ('SawBoard','WoodChisel','TapeSpan') else 4.2)/tempo,
           seed,stance=.294,stagger=-.194,seat=seated)
    u=s.u
    if action=='SawBoard':
        s.table(.809,.512,.69,.486,-.235)
        s.static([box([-.216,.84,.482],[.707,.062,.153],OAK),
                  box([-.22,.849,.402],[.688,.027,.007],SAND)])
        phase=TAU*s.C((0,.0),(.12,.225),(.364,1.709),(.717,4.17),(.888,5.075),(1,5.253))
        lift=wave(u,.89,.996)
        feed=wave(u,.062,.867)
        z=sin(phase)
        s.body(.082+.012*z+.023*feed,.012-.015*z,.017-.013*z,17.+4.*z,-8.-9.*z,-2.8*z)
        saw=[box([0,-.023,.236],[.008,.112,.435],STEEL),rod([0,-.064,0],[0,.056,0],.019,BARK),
             rod([0,.05,0],[0,.017,.083],.017,OAK),rod([0,-.064,0],[0,-.044,.083],.016,OAK)]
        for j in range(16):
            saw.append(block([0,-.078,.057+.025*j],[.009,.015,.016],IRON,degrees(33.)))
        c=V(.143+.071*lift,.951-.067*feed+.121*lift,.241+.11*z-.064*lift)
        s.tool(1,'Saw',saw,c,degrees(-11.*lift),r=.021)
        s.palm(-1,[-.123,.871,.412],EZ,-EY)
        p=wave(u,.861,.985)
        s.prop('Offcut',[box([0,0,0],[.17,.062,.153],SAND)],
              V(.233+.129*p,.84-.742*p*p,.482+.033*p),degrees(0,0,-93.*p))
        s.eyes([.142,.857,.482],.877)
        s.mark(Bite=.121,Saw=.387,Breakthrough=.864,Clear=.961)
    elif action=='PlaneStock':
        timber(s,.274,h=.858,z=.477)
        q=s.C((0,0),(.12,.037),(.364,1.),(.486,.06),(.745,1.),(.925,.0),(1,.0))
        lift=pulse(u,.425,.046)+pulse(u,.834,.053)
        s.body(.052+.043*q,.022-.048*q,.042-.075*q,10.+15.*q,9.-11.*q,-2.+4.*q)
        c=V(.0,.858+.046*lift,.315+.147*q)
        parts=[box([0,.029,0],[.091,.052,.278],OAK),box([0,.005,0],[.094,.01,.278],IRON),
               rod([0,.046,-.087],[0,.165,-.108],.021,BARK),bead([0,.087,.085],.032,BARK),
               block([0,.064,0],[.068,.115,.015],STEEL,degrees(-28))]
        s.two('Plane',parts,c,degrees(-6.*lift),[[-.013,.093,.085],[.007,.112,-.095]],axis=EY,normal=None)
        for j,at in enumerate([.173,.258,.323,.585,.693]):
            w=wave(u,at,at+.165)
            s.prop('Shaving '+str(j),[loop([0,0,0],EX,.023,.003,.042,CREAM)],
                   V((.046+.012*j)*(-1)**j*w,.946+.086*sin(PI*w)-.066*w,.389+.034*j+.093*w),
                   degrees(421*w),show=s.d*at)
        s.eyes(c+.134*EZ,.865)
        s.mark(Press=.081,Stroke=.275,Clear=.43,Finish=.725)
    elif action=='Drawknife':
        mid=np.mean(s.a.root,axis=0)
        x,y,z=mid
        s.static([box([x,y+.043,z+.413],[.134,.228,.11],BARK),box([x,y+.145,z+.385],[.122,.097,.441],OAK)])
        a=TAU*2.42*u-.93
        pull=(1.-cos(a))*.5
        clear=np.maximum(-sin(a),0.)**2
        s.body(lean=22.-28.*pull,twist=3.+5.*sin(a),roll=2.*cos(a))
        c=mid+V(.013*sin(a),.218+.052*clear,.515-.304*pull)
        parts=[box([0,0,0],[.276,.042,.073],STEEL)]
        for i in PAIR:
            parts+=[rod([i*.13,0,0],[i*.178,.021,0],.014,INK),
                    rod([i*.178,.021,-.107],[i*.178,.021,.033],.019,OAK)]
        s.two('Drawknife',parts,c,degrees(-12.+24.*clear,4.*sin(a)),[[i*.178,.021,-.036]for i in PAIR],
              axis=EZ,normal=-EY,mode='power')
        s.eyes(mid+[0,.205,.34],.829)
        s.mark(Set=.066,Draw=.263,Lift=.392)
    elif action=='FrictionDrill':
        timber(s,h=.829,z=.414)
        a=TAU*4.24*u
        dip=s.C((0,.0),(.403,1.),(.537,0.),(.916,1.),(1,.921))
        s.body(.034+.077*dip,.019*sin(a),.018,4.+14.*dip,13.*sin(a-.21),2.7*cos(a))
        s.prop('Spindle',[rod([0,0,0],[0,.576,0],.013,OAK),rod([0,0,0],[0,.06,0],.008,IRON),
                          box([0,.556,0],[.083,.01,.018],JADE)],
               [0,.83,.362],ry(4.9*sin(a)))
        for i in PAIR:
            p=V(i*(.017+.043*pulse(u,.461,.048)),1.294-.321*dip,.363+i*.082*sin(a))
            s.palm(i,p,EZ,-i*EX)
        s.eyes([0,.84,.362],.82)
        s.mark(Roll=.157,Reset=.482,Finish=.912)
    elif action=='GaugeArc':
        timber(s,.532,.913,z=.424)
        t=wave(u,.199,.763);a=-1.305+2.68*t
        up=1.-hold(u,.015,.185,.786,.969)
        c=V(-.01,.913+.143*up,.328-.038*up)
        arc=[rod([0,0,0],[0,.169,0],.007,INK),rod([0,.169,0],[.18,0,0],.009,STEEL),
             rod([0,.156,0],[.043,.234,0],.015,GOLD),bead([0,.17,0],.021,IRON)]
        s.body(.045+.045*t,-.022+.047*sin(a),.019,12.+8.*cos(a),-15.+12.*sin(a),4.*sin(a))
        # The rotating leg traces the half-circle, the off hand holds the stock.
        rot=ry(a-PI*.5)
        compass=s.prop('Compass',arc,c,rot)
        s.hand(1,compass.point([.032,.214,0]),EY,-EX,form='fruit',r=.023)
        s.palm(-1,[-.219,.914,.347],EZ,-EY)
        pts=[[-.01+.18*sin(t),.917,.328+.18*cos(t)]for t in np.linspace(-1.305,1.375,16)]
        mark_path(s,'Arc ',pts,.217,.761,PLUM)
        s.eyes(compass.point([.18,0,0]),.859)
        s.mark(Plant=.191,Describe=.489,Raise=.848)
    elif action=='WoodChisel':
        timber(s,.36,.844,z=.449)
        a=s.C((0,.32),(.15,1.),(.254,0.),(.318,.21),(.42,.943),(.522,0.),(.61,.286),
              (.708,.761),(.805,0.),(.884,.33),(1,.42))
        depth=.012*sum(wave(u,j-.033,j+.021)for j in (.254,.522,.805))
        s.body(.076-.036*a,.008+.037*a,.026,14.-7.*a,-13.+16.*a,3.*a)
        head=V(.0+.11*a,1.149+.319*a-depth,.392-.138*a)
        body=[disk([0,0,0],EY,.055,.113,OAK),disk([0,-.055,0],EY,.056,.012,BARK),
              rod([0,0,0],[.252,0,-.126],.016,BARK)]
        s.tool(1,'Mallet',body,head,degrees(-15*a,0,-26*a),axis=V(1.,0,-.5),normal=-EY,grip=[.178,0,-.089])
        c=V(0,.844-depth,.392)
        s.tool(-1,'Chisel',[box([0,.066,0],[.049,.128,.013],STEEL),rod([0,.111,0],[0,.248,0],.022,BARK),
               disk([0,.239,0],EY,.027,.016,GOLD)],c,grip=[0,.164,0])
        s.eyes(c+.052*EY,.944)
        s.mark(Strike=.254,Advance=.522,Finish=.805)
    elif action=='SquareMark':
        timber(s,.471,.912,z=.45)
        p=wave(u,.033,.272)
        q=hold(u,.215,.384,.765,.928)
        line0=wave(u,.38,.755)
        s.body(.022+.084*q,-.069+.071*p,.023,8.+17.*q,-12.+19.*line0,6.-9.*p)
        edge=V(-.179+.142*p,.925+.054*(1-p),.422-.012*p)
        square=[box([-.061,0,-.164],[.231,.023,.041],BARK),box([0,0,0],[.049,.013,.346],STEEL)]
        for k in range(11):square.append(box([.014,.008,.025*k-.111],[.02,.003,.003],INK))
        rot=ry(.418*(1.-p))
        s.prop('Try square',square,edge,rot)
        s.palm(-1,edge+mv(rot,[-.088,.014,-.164]),EZ,-EY)
        point=V(-.009+.195*(1.-q),.914+.155*(1.-q),.527-.232*line0-.107*(1.-q))
        s.tool(1,'Pencil',[rod([0,0,0],[0,.169,0],.008,SUN),rod([0,0,0],[0,.014,0],.005,INK)],
              point,degrees(-27,0,-21),grip=[0,.055,0],form='fruit',r=.021)
        mark_path(s,'Cut ',[[-.008,.916,z]for z in np.linspace(.527,.295,10)],.389,.751,INK)
        s.eyes(point,.92)
        s.mark(Square=.254,Trace=.521,Lift=.861)
    else:
        for i in PAIR:post(s,.439*i,1.537,.351,.058,BARK)
        s.static([box([0,1.553,.351],[.937,.053,.061],OAK)])
        a=wave(u,.036,.291)
        b=wave(u,.251,.732)
        back=wave(u,.837,.985)
        s.body(.043-.032*a,-.082*a+.133*b,.029,8.-4.*b,-22.*a+47.*b,8.*a-14.*b)
        left=V(-.119-.283*a+.065*back,1.076+.216*a-.076*back,.254+.054*a)
        right=V(.107-.249*a+.485*b-.049*back,1.055+.241*a-.109*back,.296+.044*a)
        hook=s.tool(-1,'Hook',[box([0,0,0],[.03,.044,.037],STEEL),box([-.012,0,.021],[.013,.042,.059],IRON)],
                    left,form='fruit',r=.023)
        case=s.tool(1,'Tape housing',[box([0,0,0],[.089,.09,.054],GOLD),disk([0,0,-.026],EZ,.032,.014,INK)],
                    right,form='fruit',r=.038)
        s.rope('Steel rule',hook.center,case.center,.01,CREAM)
        s.eyes(s.mix(left,right,wave(u,.293,.647)),.934)
        s.mark(Hook=.284,Extend=.538,Read=.796)
    return s.done()


MOVES['woodshop']=woodshop

def brickwork(s):
    s.static([box([0,.361,.438],[.872,.722,.189],MOSS),box([0,.776,.438],[.873,.12,.181],SAND)])
    for i in range(4):
        s.static([box([.218*i-.327,.776,.438],[.21,.106,.191],CLAY if i%2 else PLUM)])


def masonry(action,seed,tempo):
    s=Shot((5.14 if action in ('SealJoint','HangPlumb') else 4.37)/tempo,seed,.316,-.163)
    u=s.u
    if action=='MortarBed':
        brickwork(s)
        slide=wave(u,.251,.716)
        t=hold(u,.046,.27,.738,.918)
        s.body(.052+.054*t,.108-.158*slide,.029,9.+11.*t,18.-42.*slide,-5.+10.*slide)
        c=V(.286-.493*slide,.843+.192*(1.-t),.422-.112*(1.-t))
        r=degrees(-16.*(1.-t),0,42.-37.*t)
        trowel=[box([0,0,0],[.191,.008,.111],STEEL),rod([.046,0,0],[.052,.093,0],.013,IRON),
                rod([.047,.091,0],[.191,.091,0],.018,BARK)]
        s.tool(1,'Trowel',trowel,c,r,axis=EX,normal=-EY,grip=[.124,.091,0])
        for j in range(12):
            at=.254+.042*j
            s.prop('Mortar '+str(j),[box([0,0,0],[.044,.02,.132],ICE)],[.311-j*.042,.846,.438],show=s.d*at)
        s.palm(-1,[-.292,.839,.376],EZ,-EY,on=band(u,.47,.771,.148))
        s.eyes(c,.918)
        s.mark(Set=.225,Spread=.493,Feather=.768)
    elif action=='SeatBrick':
        brickwork(s)
        s.static([box([-.023,.848,.438],[.315,.022,.158],ICE)])
        move=wave(u,.103,.607)
        press=pulse(u,.68,.069)+.63*pulse(u,.818,.042)
        c=V(-.179+.166*move,1.044+.072*sin(PI*move)-.132*move-.009*press,.242+.192*move)
        a=degrees(9.-9.*move,-48.+48.*move+4.*sin(4.*PI*u)*press)
        s.body(.036+.052*move+.033*press,-.051+.058*move,.016,8.+9.*move+4.*press,-21.+24.*move,5.-6.*move)
        s.two('Brick',[box([0,0,0],[.242,.108,.141],CLAY),
            box([0,.053,0],[.191,.004,.1],PEACH)],c,a,[[i*.127,0,0]for i in PAIR],axis=EZ,normal=None,style='flat')
        s.eyes(c,.924)
        s.mark(Turn=.286,Bed=.603,Settle=.811)
    elif action=='FloatWall':
        s.static([box([0,.889,.532],[1.04,1.778,.146],SAND)])
        rise=s.C((0,0.),(.079,.0),(.398,.881),(.571,.206),(.896,1.),(1,.974))
        q=wave(u,.372,.593)
        c=V(-.039+.268*q+.051*rise,.82+.685*rise,.44-.106*pulse(u,.494,.057))
        s.body(.177-.154*rise,.024+.061*q,.081-.072*rise,22.-18.*rise,-11.+16.*q,-4.*rise)
        board=[box([0,0,0],[.184,.255,.023],JADE),box([0,0,.012],[.191,.259,.009],MILK),
               rod([0,-.084,-.067],[0,.084,-.067],.021,OAK)]
        for i in PAIR:board.append(rod([0,i*.074,0],[0,i*.074,-.068],.01,IRON))
        s.tool(1,'Float',board,c,degrees(0.,0.,-11.+19.*rise),grip=[0,0,-.067])
        for j in range(2):
            for k in range(6):
                at=(.112+.049*k if j==0 else .592+.055*k)
                s.prop('Plaster '+str(j)+' '+str(k),[box([0,0,0],[.201,.138,.013],ICE)],
                      [-.032+.268*j+.009*k,.834+.115*k+.101*j,.454],show=s.d*at)
        s.palm(-1,[-.217,1.141,.452],EY,EZ,on=band(u,.146,.836,.146))
        s.eyes(c,.903)
        s.mark(Spread=.249,Cross=.476,Finish=.874)
    elif action=='HangPlumb':
        post(s,.132,1.817,.527,.092,OAK)
        high=wave(u,.032,.292)
        down=hold(u,.311,.688,.813,.994)
        c=V(.044+.045*high,1.062+.442*high-.163*down,.268+.022*high)
        s.body(.049-.028*high+.183*down,-.051*down,.012+.048*down,8.-12.*high+24.*down,
               -4.-19.*down,13.*down)
        s.tool(1,'Cord spool',[disk([0,0,0],EX,.035,.091,JADE),
             disk([-.048,0,0],EX,.045,.011,OAK),disk([.048,0,0],EX,.045,.011,OAK)],c,axis=EX,normal=-EY)
        p=c+V(.072*sin(18.*u)*(1.-down),-.217-.688*high-.042*down,.021*cos(14.*u))
        s.rope('Plumb line',c,p,.003,DARK)
        s.prop('Bob',[turn_part([0,0,0],[[-.127,.001],[-.036,.041],[0.,.019]],GOLD)],p)
        hand=V(-.083+.122*down,1.06-.271*down,.296+.007*down)
        s.hand(-1,hand,EY,EX,form='fruit',close=.81-.48*down,on=band(u,.179,.853,.156))
        s.eyes(s.mix(c,p,wave(u,.257,.599)),.946)
        s.mark(Suspend=.276,Pay_out=.45,Sight=.749)
    elif action=='SetLevel':
        post(s,-.307,1.18,.409,.066,BARK)
        post(s,.306,1.122,.409,.066,BARK)
        a=wave(u,.062,.351)
        check=hold(u,.374,.592,.817,.997)
        tilt=s.C((0,-8.),(.31,-8.),(.618,2.3),(.738,-.85),(.837,0.),(1,0.))
        s.body(.032+.126*check,.069-.142*check,.024+.061*check,5.+12.*check,19.-31.*check,-7.+12.*check)
        pivot=V(-.287,1.171,.388)
        beam=s.prop('Rail',[box([.277,0,0],[.568,.047,.067],OAK)],pivot,degrees(0.,0.,tilt))
        s.hand(1,beam.point([.528,0,0]),beam.direction(EX),-EY)
        c=beam.point([.272,.052,0])+V(-.108*(1.-a),.217*(1.-a),-.121*(1.-a))
        bar=s.tool(-1,'Level',[box([0,0,0],[.376,.053,.052],GOLD),box([0,0,-.027],[.116,.034,.005],JADE)],
                    c,degrees(0,0,tilt+17.*(1.-a)),axis=EX,normal=-EY,grip=[-.123,0,0])
        s.prop('Bubble',[bead([0,0,0],.011,MILK)],bar.point([0,0,-.031])+V(tilt*.005,0,0))
        s.eyes(c,.927)
        s.mark(Settle=.336,Raise=.526,Read=.81)
    elif action=='SnapTile':
        s.table(.789)
        s.static([box([0,.827,.471],[.48,.075,.444],IRON)])
        for z in (.228,.694):
            s.static([box([.06,.887,z],[.069,.19,.038],INK)])
        s.static([rod([.06,.957,.215],[.06,.957,.699],.012,STEEL)])
        snap=wave(u,.696,.766)
        slide=wave(u,.109,.565)
        push=hold(u,.58,.741,.796,.972)
        s.body(.052+.053*slide+.062*push,.053*push,.012,9.+11.*slide+6.*push,-17.*slide,-4.*push)
        for i in PAIR:
            s.prop('Tile '+str(i),[box([0,0,0],[.191,.025,.318],SKY)],
                  V(.06+.098*i+.013*i*snap,.878+.003*snap,.452),degrees(0,0,-5.*i*snap))
        c=V(.06,.957,.316+.224*slide)
        r=degrees(79.-53.*push)
        s.prop('Shoe',[box([0,0,0],[.071,.054,.072],OAK),
              disk([0,-.04,0],EX,.027,.021,INK)],c)
        s.tool(1,'Breaker',[rod([0,0,0],[0,0,-.291],.014,STEEL),
                      rod([0,0,-.194],[0,0,-.337],.022,RED)],c,r,axis=EZ,grip=[0,0,-.228],normal=-EX)
        s.palm(-1,[-.093,.89,.42],EZ,-EY)
        s.eyes(c-.054*EY,.87)
        s.mark(Score=.352,Press=.683,Snap=.734)
    else:
        s.static([box([-.289,.758,.523],[.063,1.516,.052],OAK),
                  box([.291,.758,.523],[.063,1.516,.052],OAK),
                  box([0,1.493,.523],[.635,.053,.052],BARK)])
        up=wave(u,.081,.452);side=wave(u,.476,.904)
        tip=V(.249-.473*side,.904+.56*up,.491)
        r=degrees(6.-8.*up,35.-66.*side)
        s.body(.123-.108*up,.123-.214*side,.041-.027*up,17.-11.*up,28.-48.*side,-4.+8.*side)
        parts=[disk([0,0,-.18],EZ,.034,.231,CREAM),rod([0,0,0],[0,0,-.087],.011,MILK),
               rod([0,0,-.278],[0,-.143,-.306],.019,INK),rod([0,0,-.285],[0,0,-.407],.009,IRON)]
        gun=s.prop('Caulk gun',parts,tip,r)
        s.hand(1,gun.point([0,-.067,-.291]),gun.direction(EY),-EX,close=.849+.139*cos(TAU*5.*u))
        s.hand(-1,gun.point([0,0,-.151]),gun.direction(EZ),EX,mode='power')
        mark_path(s,'Rise ',[[.249,v,.491]for v in np.linspace(.904,1.464,10)],.081,.452,ICE,.011)
        mark_path(s,'Top ',[[v,1.464,.491]for v in np.linspace(.249,-.224,10)],.476,.904,ICE,.011)
        s.eyes(tip,.94)
        s.mark(Up=.271,Corner=.467,Across=.695,Release=.917)
    return s.done()


MOVES['masonry']=masonry

def forge(action,seed,tempo):
    s=Shot((4.93 if action in ('ArcSeam','Quench','TwistIron') else 4.25)/tempo,seed,.296,-.174)
    u=s.u
    if action=='Ratchet':
        post(s,-.097,1.414,.53,.127,PINE)
        flange=V(-.078,1.262,.411)
        s.static([disk(flange,EZ,.196,.078,STEEL),disk(flange-.033*EZ,EZ,.107,.056,INK)])
        for a in np.arange(1,8)*PI/4:
            s.static([disk(flange+V(.143*cos(a),.143*sin(a),-.046),EZ,.021,.032,GOLD,6)])
        phase=TAU*s.C((0,0),(.117,.417),(.792,3.47),(.968,4.),(1.,4.))
        angle=.368+.611*cos(phase)
        s.body(.04+.029*sin(phase),.047-.021*cos(phase),.018,4.+5.*sin(phase-.1),8.-6.*cos(phase),-4.*sin(phase))
        pivot=flange+[.143,0,-.094]
        socket=[disk([0,0,.033],EZ,.03,.058,GOLD,6),disk([0,0,0],EZ,.044,.034,IRON),
                rod([0,0,0],[.232,0,0],.014,STEEL),rod([.152,0,0],[.274,0,0],.021,RED)]
        tool=s.prop('Ratchet',socket,pivot,xyz(z=angle))
        s.hand(1,tool.point([.216,0,0]),tool.direction(EX),-EY+.39*EZ,mode='power')
        s.hand(-1,[-.244,1.245,.394],EY,EX,form='fruit',r=.032)
        s.eyes(pivot,.817)
        s.mark(Engage=.107,Drive=.321,Release=.863)
    elif action=='BendTube':
        s.table(.865)
        pos=V(-.031,.932,.446)
        a=1.554*wave(u,.165,.742)
        s.body(.042+.064*sin(a),.045-.052*sin(a),.029,21.-10.*sin(a),-11.+27.*sin(a),-6.+11.*sin(a))
        s.static([disk(pos,EY,.086,.129,INK),box([-.187,.887,.54],[.096,.044,.105],JADE),
                   rod([-.338,.929,.545],[-.031,.929,.545],.014,GOLD)])
        pivot=s.prop('Bed lever',[rod([0,.08,0],[.324,.08,.017],.013,STEEL),rod([.293,.039,.017],[.293,.223,.017],.022,JADE),
                     disk([0,.018,.141],EY,.032,.129,IRON),rod([0,.078,0],[0,.078,.141],.019,IRON)],pos,ry(a))
        s.hand(1,pivot.point([.293,.151,.017]),EY,-EX)
        s.static([rod([-.217,.94,.404],[-.217,.94,.537],.022,INK)])
        s.hand(-1,[-.217,.94,.404],EZ,-EY,mode='power')
        last=pos+V(0,0,.099)
        for i in range(1,10):
            v=a*i/9.
            here=pos+V(.099*sin(v)+.0002*i,0,.099*cos(v))
            s.rope('Bend '+str(i),last,here,.014,GOLD)
            last=here
        s.rope('Tube',last,last+V(cos(a),0,-sin(a))*(.367-.099*a)[:,None],.014,GOLD)
        s.eyes(pos+.052*EZ,.888)
        s.mark(Brace=.15,Sweep=.472,Check=.813)
    elif action=='Bellows':
        s.table(.752)
        pivot=V(-.306,.858,.413)
        a=TAU*2.63*u-.941
        beta=.343+.311*cos(a)
        s.body(.11-.033*cos(a),.014+.012*cos(a),.016-.009*cos(a),16.-6.*cos(a),-4.+6.*sin(a),-6.+7.*cos(a))
        s.static([box([-.061,.803,.412],[.514,.086,.232],OAK),rod([-.476,.858,.413],pivot,.024,IRON)])
        lid=s.prop('Bellows board',[box([.237,0,0],[.478,.037,.228],BARK),
                 rod([.408,0,0],[.582,0,0],.022,OAK)],pivot,xyz(z=beta))
        for j in range(1,6):
            s.prop('Folds '+str(j),[box([.235,0,0],[.445,.045,.209 if j%2 else .224],PLUM if j%2 else CLAY)],
                   pivot,xyz(z=beta*(j-.25)/6.))
        s.hand(1,lid.point([.536,0,0]),lid.direction(EX),-EY)
        s.palm(-1,[-.289,.885,.34],EZ,-EY)
        s.eyes([-.56,.89,.434],.765)
        s.mark(Fill=.078,Puff=.243,Refill=.46)
    elif action=='Quench':
        s.table(.697,.58,.967,.521)
        tank=V(-.169,.716,.535)
        s.static([disk(tank+.074*EY,EY,.156,.169,INK),loop(tank+.191*EY,EY,.163,.018,.091,IRON),
                  disk(tank+.176*EY,EY,.152,.033,SKY),box([.24,.815,.522],[.236,.232,.203],IRON)])
        cross0=wave(u,.076,.479)
        dip=hold(u,.442,.631,.765,.968)
        c=V(.264-.423*cross0,.954+.206*sin(PI*cross0)+.13*cross0-.228*dip,.536-.118*sin(PI*cross0))
        r=degrees(23.+16.*dip,11.-44.*cross0)
        s.body(.056-.023*sin(PI*cross0)+.082*dip,.061-.139*cross0,.023,11.-9.*sin(PI*cross0)+9.*dip,
               24.-56.*cross0,7.*cross0)
        tongs=[rod([i*.041,0,-.316],[-i*.018,0,0],.012,IRON)for i in PAIR]
        tongs.append(disk([0,0,-.095],EY,.02,.044,GOLD))
        obj=s.tool(1,'Tongs',tongs,c,r,axis=EZ,normal=-EY,grip=[0,0,-.242],mode='power')
        stop=.585*s.d
        for label,tone,begin,end in [('Hot steel',SUN,None,stop),('Cooled steel',STEEL,stop,None)]:
            s.prop(label,[box([0,0,.063],[.053,.031,.184],tone)],obj.center,r,show=begin,hide=end)
        for j in range(4):
            a=wave(u,.55+.036*j,.791+.043*j)
            s.prop('Vapour '+str(j),[bead([0,0,0],.031+.006*j,ICE,1.36)],
                   V(-.161+.049*sin(j*2.116)+.055*a,.92+.276*a,.524+.061*cos(j*1.718)),
                   show=s.d*(.55+.036*j),hide=s.d*(.787+.044*j))
        s.eyes(c,.91)
        s.mark(Lift=.156,Cross=.368,Cool=.672,Raise=.927)
    elif action=='ArcSeam':
        s.table(.93)
        for i in PAIR:s.static([box([i*.117,.957,.459],[.231,.051,.241],IRON)])
        mask=hold(u,.044,.257,.808,.986)
        feed=wave(u,.329,.756)
        s.body(.067+.054*mask,-.055+.109*feed,.032,13.+14.*mask,-13.+23.*feed,4.-9.*feed)
        c=s.mix([-.291,1.038,.216],s.a.at(5)+[.001,-.022,.153],mask)
        shield=[box([0,.0,0],[.209,.246,.022],INK),box([0,.045,-.011],[.149,.061,.004],GLASS),
                box([0,.045,.012],[.149,.061,.005],BLUE),rod([-.074,-.111,0],[-.085,-.25,0],.016,BARK)]
        s.tool(-1,'Shield',shield,c,degrees(-12.-17.*mask),grip=[-.083,-.174,0],axis=EY)
        point=V(.13*(1-mask),.995+.136*(1-mask),.564-.216*feed-(.151-.204*feed)*(1.-mask))
        wand=s.tool(1,'Welding torch',[rod([0,0,0],[.041,.061,-.041],.013,STEEL),
                    rod([.041,.061,-.041],[.191,.146,-.133],.021,INK)],point,axis=V(.151,.084,-.092),normal=-EY,grip=[.122,.105,-.089])
        # Contact lies on the grip behind the tip.
        s.rope('Lead',wand.point([.19,.146,-.133]),V(.464,.319,.18),.007,INK)
        mark_path(s,'Bead ',[[0,.985,z]for z in np.linspace(.564,.348,11)],.329,.756,STEEL,.009)
        s.prop('Arc',[bead([0,0,0],.018,GLASS)],point,show=s.d*.324,hide=s.d*.759)
        s.eyes(point,.828)
        s.mark(Mask=.187,Strike=.325,Seam=.557,Inspect=.901)
    elif action=='FileEdge':
        s.table(.788)
        s.static([box([0,.844,.402],[.292,.111,.157],JADE),box([0,.926,.358],[.089,.152,.044],STEEL)])
        a=TAU*3.57*u
        p=sin(a)
        s.body(.067+.016*p,.061*p,.009,15.+3.*p,1.+16.*p,-6.*p)
        c=V(.118*p,1.018+.043*np.maximum(0.,-cos(a))**2,.358-.044*p)
        rot=degrees(0,28.+7.*sin(a),4.*sin(a))
        parts=[box([-.051,0,0],[.347,.019,.051],STEEL),rod([.122,0,0],[.255,0,0],.022,BARK)]
        for j in range(12):
            parts.append(block([-.211+.027*j,.009,0],[.006,.003,.049],IRON,ry(-.27)))
        obj=s.prop('File',parts,c,rot)
        s.hand(1,obj.point([.188,0,0]),obj.direction(EX),-EY)
        s.palm(-1,obj.point([-.148,.011,0]),obj.direction(EZ),-EY)
        s.eyes([0,1.022,.358],.869)
        s.mark(Cut=.184,Lift=.256,Set=.417)
    elif action=='TwistIron':
        s.table(.765)
        s.static([box([0,.842,.486],[.29,.156,.152],PINE),box([0,.954,.431],[.18,.083,.157],INK)])
        a=s.C((0.,-.16),(.17,-.62),(.419,.32),(.512,.245),(.771,1.158),(.851,1.079),(1.,1.081))
        c=V(0,1.198,.373)
        s.body(.057+.041*sin(a),-.038*sin(a),.018,11.+6.*cos(a),-9.+29.*sin(a),8.*sin(a))
        for j in range(11):
            s.prop('Iron '+str(j),[box([0,0,0],[.045,.021,.045],CLAY if j<7 else IRON)],
                   V(0,.996+.019*j,.373),ry(a*j/10.))
        handle=s.prop('Twisting key',[rod([0,0,-.258],[0,0,.258],.017,STEEL),
             box([0,0,0],[.084,.064,.079],IRON)]+[rod([0,-.04,.191*i],[0,.123,.191*i],.019,BARK)for i in PAIR],
             c,ry(1.155+a))
        for i in PAIR:
            s.hand(i,handle.point([0,.043,.191*i]),EY,-i*EX)
        s.eyes(c-.115*EY,.82)
        s.mark(Load=.159,Take_up=.414,Twist=.72,Set=.889)
    else:
        for i in PAIR:post(s,i*.317,.943,.624,.089,PINE)
        s.static([box([0,.909,.644],[.795,.071,.317],IRON),box([0,.952,.63],[.543,.011,.271],STEEL)])
        p=s.C((0,.0),(.115,.031),(.426,.635),(.637,1.),(.746,.982),(1,.056))
        s.body(.114-.091*p,.033-.057*p,.047-.021*p,22.-25.*p,4.-11.*p,2.-5.*p)
        pivot=V(0,.946,.484)
        frame0=[box([0,0,-.079],[.623,.023,.158],JADE),rod([-.344,0,-.221],[.344,0,-.221],.021,BARK)]
        for i in PAIR:frame0.append(rod([i*.26,0,0],[i*.26,0,-.223],.018,INK))
        hinge=s.prop('Folding leaf',frame0,pivot,degrees(-8.+93.*p))
        for i in PAIR:s.hand(i,hinge.point([i*.19,0,-.221]),EX,-EY)
        s.prop('Fold',[box([0,.012,-.079],[.544,.011,.163],STEEL)],pivot,degrees(-8.+93.*np.maximum.accumulate(p)))
        s.eyes(pivot,.834)
        s.mark(Lift=.25,Bend=.63,Release=.864)
    return s.done()


MOVES['forge']=forge

def handcraft(action,seed,tempo):
    seated=action in ('Shuttle','PotThrow','StitchSaddle')
    s=Shot((5.36 if action in ('Shuttle','LetterPress','SpinDrop') else 4.65)/tempo,seed,.271,-.167,seat=seated)
    u=s.u
    base=np.mean(s.a.root,axis=0) if seated else V(0,.851,.0)
    x,y,z=base
    if action=='Shuttle':
        for i in PAIR:post(s,x+i*.337,y+.507,z+.495,.043,BARK)
        s.static([box(base+[0,.136,.477],[.734,.052,.452],OAK),
                  box(base+[0,.513,.494],[.734,.041,.062],BARK)])
        for i in range(13):
            s.static([rod(base+[i*.041-.246,.169,.258],base+[i*.041-.246,.187,.629],.0045,CREAM)])
        a=wave(u,.078,.392)
        b=hold(u,.483,.69,.711,.944)
        c=base+V(.248-.508*a,.206+.029*sin(PI*a),.338-.012*a)
        s.body(lean=12.+11.*sin(PI*a)-9.*b,twist=19.-37.*a+17.*wave(u,.397,.574),roll=6.*sin(PI*2*a))
        s.prop('Shuttle',[box([0,0,0],[.176,.033,.049],GOLD),disk([0,0,0],EX,.023,.098,RED)],c)
        beater=s.prop('Reed',[box([0,0,0],[.588,.031,.041],BARK),box([0,-.075,0],[.541,.142,.017],STEEL)],
                      base+V(0,.329,.482-.191*b))
        s.rope('Weft',base+[.284,.192,.342],c,.005,RED)
        for i in PAIR:
            transfer=wave(u,.351 if i==1 else .447,.547 if i==1 else .619)
            t=wave(u,.149,.277) if i<0 else 1.-wave(u,.176,.316)
            catch=s.mix(base+[i*.23,.267,.341],c+V(.062*i,.014,0),t)
            hand=s.mix(catch,beater.point([.197*i,.007,0]),transfer)+V(0,.069*sin(PI*transfer),0)
            s.hand(i,hand,EX,-EY,close=.62+.334*t-.29*sin(PI*transfer))
        s.eyes(s.mix(c,beater.center,wave(u,.422,.566)),.853)
        s.mark(Pass=.165,Catch=.281,Grip_reed=.603,Beat=.708)
    elif action=='SpinDrop':
        raise0=wave(u,.049,.341)
        draw=wave(u,.259,.694)
        wind=wave(u,.748,.975)
        s.body(.055-.038*raise0+.067*draw,.071-.123*draw,.025,7.-8.*raise0+11.*draw,13.-27.*draw,-6.+11.*draw)
        top=V(-.039-.132*draw,1.127+.265*raise0-.093*wind,.324+.028*draw)
        s.tool(-1,'Roving',[bead([0,0,0],.051,CREAM,1.438),bead([0,.055,0],.042,MILK)],top,form='fruit',r=.039)
        weight=top+V(.036+.116*sin(11.*u)*draw,-.203-.544*draw+.419*wind,.01+.023*cos(14.*u)*draw)
        s.prop('Whorl',[disk([0,0,0],EY,.067,.039,OAK),rod([0,-.085,0],[0,.176,0],.008,BARK),
                  disk([0,.055,0],EY,.032,.078,CREAM),box([.049,.022,0],[.023,.005,.024],RED)],weight,ry(TAU*12.*u))
        s.rope('Yarn',top,weight+.175*EY,.0045,MILK)
        c=s.mix(weight+.125*EY,top+V(.084,-.142,0.),hold(u,.238,.439,.638,.827))
        s.hand(1,c,EY,-EX,form='fruit',r=.019,close=.747+.161*cos(12.*u))
        s.eyes(s.mix(top,weight,wave(u,.169,.698)),.817)
        s.mark(Spin=.133,Draft=.418,Hang=.648,Wind=.889)
    elif action=='PotThrow':
        m=base+[.002,.122,.393]
        s.static([disk([m[0],m[1]*.5,m[2]],EY,.16,m[1],IRON)])
        s.prop('Wheel',[disk([0,0,0],EY,.236,.035,OAK),box([.192,.018,0],[.046,.005,.021],MILK)],m,ry(TAU*5.87*u))
        pull=s.C((0,.013),(.198,0),(.438,.749),(.552,.628),(.764,1.),(1,.968))
        neck=wave(u,.423,.742)
        s.body(lean=23.-18.*pull,twist=6.-12.*neck,roll=3.*sin(TAU*u))
        for j in range(8):
            h=.033+.023*j
            r=.101+.009*sin(.603*j)-.004*j
            s.prop('Clay '+str(j),[loop([0,0,0],EY,r,.023,.03,CLAY if j%2 else PEACH,n=36)],
                   m+V(0,.034+(h-.033)*(.31+.69*pull),0),ry(TAU*5.87*u))
        s.static([disk(m+.028*EY,EY,.098,.022,CLAY)])
        for i in PAIR:
            hand=m+V(i*(.109-.035*neck+.027*pulse(u,.12,.072)),.053+.14*pull+.023*i*neck,-.022+.035*i*pull)
            s.palm(i,hand,EZ,-i*EX)
        s.eyes(m+.116*EY,.944)
        s.mark(Centre=.168,Draw=.354,Neck=.658,Lip=.839)
    elif action=='WireLoop':
        post(s,-.189,1.472,.517,.069,PINE)
        s.static([box([-.071,1.235,.477],[.361,.171,.127],JADE),disk([.025,1.23,.398],EZ,.082,.142,IRON)])
        p=TAU*s.C((0,0),(.124,.149),(.694,1.607),(.921,2.),(1.,2.))
        s.body(.042+.037*sin(p),.046*cos(p),.022,7.+4.*sin(p),-12.+8.*cos(p),4.*cos(p))
        radial=V(.144*cos(p),.144*sin(p),.013*p/TAU)
        axis=V(.025,1.23,.319)
        c=axis+radial
        s.hand(1,c,EY,-EX,form='fruit',r=.024)
        s.hand(-1,[-.162,1.223,.393],EY,EX,form='fruit')
        anchor=axis+.066*EZ+V(.087*cos(p),.087*sin(p),-.013*p/TAU)
        s.rope('Loose end',anchor,c,.007,GOLD)
        pts=[axis+.066*EZ+V(.087*cos(q),.087*sin(q),-.013*q/TAU)for q in np.linspace(0.,4*PI,31)]
        for k in range(30):
            s.prop('Wire '+str(k),[rod(pts[k],pts[k+1],.007,GOLD,8)],V(0,0,0),show=s.d*np.interp((k+1)*4.*PI/30,p,u))
        s.eyes(axis,.889)
        s.mark(Hook=.045,Wrap=.406,Finish=.905)
    elif action=='StitchSaddle':
        p=base+[0.,.249,.341]
        s.static([box(p-[0,.102,0],[.055,.227,.166],BARK),box(p,[.029,.064,.179],OAK),
                  box(p-[0,.214,0],[.352,.026,.218],SAND)])
        a=s.C((0,.72),(.208,.0),(.421,1.),(.583,.049),(.79,.878),(.963,.252),(1,.21))
        s.body(lean=21.-23.*a,twist=13.*sin(TAU*2.51*u),roll=4.*cos(TAU*u))
        for i in PAIR:
            c=p+V(i*(.041+.291*a),.012+.097*a+.026*i*cos(13.*u),-.107*a-.037*wave(u,.435,.637))
            needle=s.tool(i,'Needle '+str(i),[rod([-.058,0,0],[.058,0,.005],.003,STEEL)],c,form='fruit',r=.018)
            s.rope('Thread '+str(i),p+V(i*.015,.015,-.037*wave(u,.435,.637)),needle.center,.003,CREAM)
        s.eyes(p,.89)
        s.mark(Pass=.191,Draw=.416,Second=.586,Lock=.788)
    elif action=='LetterPress':
        s.table(.828)
        s.static([box([0,.871,.478],[.534,.086,.393],JADE)])
        close=hold(u,.072,.278,.394,.602)
        lift=wave(u,.728,.949)
        s.body(.063+.08*close-.029*lift,.051-.104*lift,.018+.019*close,13.+9.*close-12.*lift,
               14.-26.*lift,3.-6.*close)
        pivot=V(0,.981,.572)
        lid=s.prop('Platen',[box([0,0,-.14],[.441,.065,.295],BARK),
                        box([0,-.044,-.14],[.397,.024,.25],INK),
                        rod([-.112,.058,-.245],[.112,.058,-.245],.021,OAK)],
                   pivot,degrees(47.-47.*close))
        s.hand(1,lid.point([.069,.058,-.245]),EX,-EY,mode='power')
        paper=V(-.102*lift,.919+.214*lift,.43-.143*lift)
        rot=degrees(-51.*lift,-13.*lift)
        s.prop('Sheet',[box([0,0,0],[.403,.009,.278],MILK)],paper,rot)
        s.prop('Impression',[loop([0,.006,0],EY,.08,.015,.005,RED)]+[
               box([.047*k,.006,0],[.018,.006,.067-.022*abs(k)],PINE)for k in range(-1,2)],paper,rot,show=.324*s.d)
        s.hand(-1,paper+mv(rot,[-.176,.01,-.077]),EX,-EY,on=wave(u,.511,.702),form='fruit')
        s.eyes(paper,.871)
        s.mark(Close=.232,Press=.35,Open=.536,Peel=.827)
    elif action=='GlassCurve':
        s.table(.863)
        s.static([box([0,.877,.448],[.531,.027,.364],GLASS)])
        t=wave(u,.157,.809)
        h=1.-hold(u,.028,.151,.818,.987)
        s.body(.089+.061*sin(PI*t),-.08+.162*t,.028,17.+11.*sin(PI*t),-21.+41.*t,7.-13.*t)
        def traced(w):return V(-.175+.386*w,.893,.497-.143*w-.059*sin(TAU*w))
        c=traced(t)+V(.053*h,.158*h,-.069*h)
        cutter=[rod([0,0,0],[0,.144,0],.013,OAK),disk([0,.0,0],EX,.009,.007,STEEL)]
        s.tool(1,'Glass scorer',cutter,c,degrees(-31.+12*cos(TAU*t),0,-36.+32.*t),grip=[0,.069,0])
        s.palm(-1,[-.178,.892,.332],EZ,-EY)
        mark_path(s,'Score ',traced(np.linspace(0.,1.,17)),.157,.809,MILK,.004)
        s.eyes(c,.934)
        s.mark(Set=.154,Sweep=.417,Reverse_curve=.567,Clear=.909)
    else:
        post(s,.242,1.752,.553,.05,IRON)
        s.static([box([.124,1.74,.471],[.296,.057,.218],GOLD),loop([.027,1.636,.392],EZ,.092,.023,.031,IRON)])
        up=wave(u,.097,.536)
        hook=wave(u,.542,.754)
        lower=wave(u,.735,.921)
        c=V(-.153+.11*up+.045*hook,.911+.583*up-.06*lower,.291+.027*up+.064*hook)
        r=degrees(0,0,43.-34.*up-17.*hook)
        s.body(.119-.098*up,.027-.04*up,.018,13.-17.*up,-21.+24.*up,7.-9.*up)
        parts=line([[0,-.136,0],[0,.056,0],[-.018,.124,0],[.024,.16,0],[.074,.142,0],[.081,.098,0]],.019,RED)
        parts.append(loop([0,-.16,0],EZ,.046,.012,.021,IRON))
        attached=s.prop('Hook',parts,c,r)
        s.hand(1,attached.point([0,.013,0]),attached.direction(EY),-EX)
        low=attached.point([0,-.195,0])
        s.hand(-1,low,EY,EX)
        for i in PAIR:s.rope('Sling '+str(i),low,V(.175*i,.479,.437),.016,SAND)
        s.static([box([0,.281,.439],[.522,.41,.237],OAK)])
        s.eyes(s.mix(c,[.027,1.614,.384],wave(u,.324,.631)),.912)
        s.mark(Lift=.312,Engage=.605,Settle=.885)
    return s.done()


MOVES['handcraft']=handcraft
