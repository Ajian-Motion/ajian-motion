"""Short scenes for a neighbourhood square. +Y up, +Z forward. All props
are generated at the same sample times as the neutral character.
"""
from art_support import *
from art_perform import Cue, make_gesture


def _bouquet():
    # Sleeve and ribbon around the stems, petals around separate centres.
    parts=[rod([0,-.134,0],[0,.094,0],.018,LEAF),
           turn_part([0,0,0],[[-.085,0],[-.083,.027],[.046,.025],[.132,.103],
                              [.127,.096],[.029,.014],[-.084,.014]],SAND,detail=9),
           cylinder([0,.055,0],.037,.021,RED)]
    for k in PAIR:
        parts+=[loop([k*.028,.059,.035],EZ,.023,.009,.006,RED),
                plank([0,.054,.034],[k*.049,-.02,.041],.014,.005,PLUM)]
    for i,tone in enumerate((MILK,PEACH,RED,CREAM,PEACH,RED)):
        a=TAU*i/5
        axis=V(cos(a),0,sin(a))
        c=V(0,.183,0) if i==5 else axis*.066+EY*(.151+.009*cos(a*2))
        n=unit(EY+.49*axis)
        r=along(n)
        parts.extend([rod([0,.062,0],c,.004,LEAF),
                      bead(c+.011*n,.014,GOLD,.83,10,r)])
        for j in range(5):
            p=TAU*j/5
            parts.append(bead(c+mv(r,V(.021*cos(p),.002,.021*sin(p))),
                              .019,tone,.59,8,r))
        if i<5:
            parts.append(bead(.075*axis+EY*.14,.018,LEAF,2.4,8,along(axis+.9*EY)))
    return parts


def _posy(s):
    u=s.u
    lift=hold(u,.122,.408,.649,.932)
    inhale=hold(u,.333,.548,.602,.819)
    see=hold(u,.01,.204,.791,.984)
    s.tilt(.008+.019*lift-.014*inhale,-.037+.032*lift,.015*lift,
           2+8.4*lift-6.2*inhale,-9+10*lift,3.-5.5*inhale)
    s.look(V(.03-.084*lift,1.06+.119*lift,.461),.17+.59*see)
    r=s.face@degrees(-9-21*lift+4*inhale,18.-28*lift,7.+3*see)
    near=s.a.at(5)+mv(s.a.r[5],V(.004,-.019,.154-.019*inhale))
    grip=s.mix(s.at(V(.097-.054*see,1.013+.077*see,.314)),near-mv(r,.194*EY),lift)
    bunch=s.tool(1,'Posy',_bouquet(),grip,r,mode='power',r=.026)
    support=hold(u,.018,.304,.755,.988)
    s.palm(-1,bunch.point([-.077,.094,-.003]),EY+.41*EZ,EX+.25*EY,
           on=support,name='Flower sleeve')
    make_gesture(-1,s.a,'bend',support)
    s.mark(Notice=.093,Lift=.254,Breathe_in=.489,Exhale=.68,Lower=.856)


def _plane():
    # Two folded triangular wings, tapering towards a contrasting nose.
    parts=[plank([0,-.013,-.081],[0,.025,.128],.007,.047,BLUE)]
    for k in PAIR:
        r=degrees(0,0,k*8)
        for j in range(18):
            w=.115*(1-(j+.5)/18)
            at=mv(r,V(w*k*.5,0,-.097+.015*j))+EY*.034
            parts.append(block(at,[w,.005,.0153],MILK if j<15 else PEACH,r))
        parts.append(rod([k*.112,.05,-.097],[0,.035,.172],.0025,SKY))
    return parts


def _glider(s):
    u=s.u
    draw=hold(u,.08,.365,.38,.545)
    fling=pulse(u,.569,.115)
    effort=min(1.,(s.d/3.45)**1.5)
    s.tilt(.011+.04*draw+.039*fling,effort*(.052*draw-.06*fling),
           effort*(.038*draw-.042*fling),2-8*draw+14*fling,22*draw-27*fling,4*draw-5*fling)
    release=.483
    p=s.path((0,.172,1.096,.323),(.154,.182,1.252,.373),
             (.35,.327,1.464,.111),(.392,.339,1.489,.086),
             (.455,.264,1.481,.281),(.518,.099,1.399,.548),
             (.585,.012,1.248,.546),(.746,.061,1.016,.291),(1,.206,.867,.131))
    r=s.face@degrees(-10.-6*draw+13*fling,-8+11*draw-12*fling,3-11*draw)
    guide=1.-wave(u,.624,.962)
    grasp=1.-wave(u,release-.019,release+.079)
    hand=s.hand(1,s.at(p),mv(r,EY),-EX,mode='power',r=.022,
                on=guide,close=grasp,name='Fold')
    s.a.contacts[1].touch=grasp
    s.play(-1,V(-.323-.107*fling,1.036-.089*fling,.317-.372*fling),
           EZ-.49*EY,EX,on=.93*hold(u,.073,.325,.574,.864))
    # Continue the hand's velocity at release, then bank and lose lift.
    i=int(round(release*(s.n-1)))
    rate=3.45/s.d
    dt=np.maximum(0,s.t-s.t[i])*rate
    v0=(hand[i+1]-hand[i-1])*(HZ*.5/rate)
    flight=hand[i]+v0*dt[:,None]+V(.18*dt**2,.29*(1-np.exp(-4*dt))**2-.237*dt**2,-.141*dt**2)
    flight[:,1]=np.maximum(.072,flight[:,1])
    center=hand.copy()
    center[i:]=flight[i:]
    bank=wave(dt,0,.75)
    rot=r.copy()
    rot[i:]=r[i]@degrees(-7*bank+22*wave(dt,.48,1.51),17*bank,14*sin(3.4*dt))[i:]
    s.prop('Paper plane',_plane(),center,rot)
    s.eyes(s.mix(s.at([.081,1.556,2.49]),flight,wave(u,.464,.622)),.91)
    s.mark(Aim=.17,Draw_back=.377,Launch=i/(s.n-1),Follow_through=.576,Watch=.812)


def _bubbles(s):
    u=s.u
    up=hold(u,.079,.323,.59,.85)
    breath=hold(u,.319,.476,.592,.734)
    watch=wave(u,.568,.846)
    s.tilt(.018+.015*breath-.018*watch,-.035*up+.037*watch,
           .008*up,2+6*breath-6*watch,-7*up+11*watch,2*up-3*watch)
    s.look(V(.029+.592*watch,1.064+.349*up+.845*watch,.55+.854*watch),.82)
    s.grip_tool(-1,'Bubble solution',vessel(.038,.133,SKY),
                V(-.127-.084*up,1.076-.075*up,.289-.082*up),
                degrees(3.,0.,4.-6.*up),r=.034)
    r=s.face@degrees(2+4*breath,8.-11.*up,16+7*up)
    loop_center=s.a.at(5)+mv(s.a.r[5],V(.0,-.024,.178+.032*breath))
    target=s.mix(s.at(V(.196,1.094+.042*watch,.277)),
                 loop_center-mv(r,.16*EY),up)
    wand=[rod([0,-.061,0],[0,.058,0],.016,PEACH),
          rod([0,.057,0],[0,.128,0],.006,GOLD),
          loop([0,.16,0],EZ,.039,.006,.009,PEACH)]
    obj=s.tool(1,'Bubble wand',wand,target,r,mode='power',r=.022)
    for j,(time,size,tone) in enumerate(((.383,.049,SKY),(.441,.034,ICE),(.496,.055,GLASS),(.55,.026,SKY))):
        i=int(round((s.n-1)*time))
        t=np.maximum(0.,s.t-s.t[i])
        p=obj.point([0,.16,0])[i]+V((.16-.079*j)*t+.045*sin(4*t+j)-.045*sin(j),
                 (.126+.037*(3-j))*t+.046*sin(t*4.6),
                 .021+.411*t/(1+.194*t))
        shape=[loop([0,0,0],EZ,size,.0035,.004,tone),
               loop([0,0,0],EX,size,.0019,.003,ICE),
               bead([-.45*size,.64*size,.58*size],size*.185,MILK,1.,8)]
        s.prop('Bubble '+str(j+1),shape,p,degrees(0,13+9*sin(3*t)),show=s.t[i])
    s.mark(Lift=.16,Blow=.363,Last_bubble=.55,Follow=.79)


def _pigeon(s,name,x,z,yaw,arrive):
    u=s.u
    ground=V(x,.076,z)
    turn=ry(RAD*yaw)
    peck=(pulse(u,arrive,.048)+.88*pulse(u,arrive+.148,.044))
    head=turn@degrees(4+46*peck,-17+29*wave(u,.24,arrive),0.)
    parts=[bead([0,.013,.095],.041,IRON,.979,12),
           bead([0,.022,.05],.032,PINE,1.18,10),
           rod([0,.004,.115],[0,.0,.154],.009,PEACH)]
    for k in PAIR:
        parts.append(bead([.037*k,.023,.101],.006,COAL,1,8))
    s.prop(name+' head',parts,ground+mv(turn,[0,.047,.012]),head)
    body=[bead([0,.012,-.014],.066,STEEL,1.26,14,degrees(68)),
          block([0,.035,-.113],[.076,.021,.082],INK,degrees(18))]
    for k in PAIR:
        body+=[bead([.045*k,.022,-.021],.037,BLUE,1.97,10,degrees(66)),
               rod([.024*k,0,-.019],[.024*k,-.071,.006],.005,CLAY),
               rod([.024*k,-.071,.006],[.027*k,-.071,.031],.005,PEACH)]
    s.stage.put(body,ground,turn)


def _pigeons(s):
    u=s.u
    reach=hold(u,.021,.285,.345,.525)
    cast=pulse(u,.572,.134)
    lean=hold(u,.254,.57,.777,.999)
    s.tilt(.019+.024*reach+.094*lean,.027*cast-.042*reach,.037*lean,
           6+12*reach+19*lean,-18*reach+18*cast,4*reach-6*cast)
    c=s.at(V(-.138+.076*reach-.077*cast,1.025+.012*reach,.309+.057*reach-.048*cast))
    cup=s.tool(-1,'Grain cup',vessel(.051,.128,JADE)+[disk([0,.064,0],EY,.044,.008,GOLD)],
               c,s.face,r=.042,mode='power')
    palm=s.path((0,.181,1.011,.269),(.18,.108,1.189,.281),
                (.312,.025,1.185,.288),(.426,.137,1.164,.347),
                (.535,.236,1.027,.443),(.581,.295,1.055,.481),
                (.699,.331,1.1,.403),(.969,.213,.887,.144))
    p=s.mix(s.at(palm),cup.point(V(.057,.159-.074*pulse(u,.287,.067),-.025)),reach)
    close=hold(u,.181,.302,.487,.572)
    h=s.palm(1,p,V(-.76+.92*cast,-.53+.44*cast,.263+.56*cast),
             V(-.08,-.99,-.09),on=1.-wave(u,.77,.993),name='Scatter',solver='offset')
    make_gesture(1,s.a,(.74,.658,.28,.31,.39),close)
    for j in range(7):
        i=int((.501+.009*j)*(s.n-1))
        start=h[i]+V(-.022,.0,.029)
        goal=V(-.278+.082*j,.009,.714+.119*cos(4*j))
        t=np.maximum(0.,s.t-s.t[i])
        rise=.62+.36*cos(j*1.42)
        dur=(rise+np.sqrt(rise**2+19.62*(start[1]-goal[1])))/9.81
        q=np.minimum(1.,t/dur)
        pos=s.mix(start,goal,q)+V(0,4.905*dur**2*q*(1-q),0)
        s.prop('Grain '+str(j+1),[bead([0,0,0],.009,GOLD,1,7)],pos,show=s.t[i])
    _pigeon(s,'Blue',-.335,.741,91,.747)
    _pigeon(s,'Grey',.29,.716,-77,.788)
    s.eyes(s.mix(c,V(.27-.55*wave(u,.574,.906),.09,.74),wave(u,.33,.558)),.88)
    s.mark(Pinch=.299,Scatter=.537,Land=.665,Peck=.75)


def _umbrella(s):
    u=s.u
    palm=hold(u,.012,.199,.361,.56)
    share=wave(u,.413,.766)
    raise_=hold(u,.417,.65,.75,.985)
    s.tilt(.009+.031*palm-.007*raise_,-.035*palm-.052*share,
           .01,5*palm-4*raise_,-16*palm+19*share,4*palm-5*raise_)
    s.look(s.mix([-.57,1.02,.48],[1.12,1.467,.32],wave(u,.297,.553)),.851)
    s.play(-1,V(-.43+.243*share,1.096+.077*share,.325-.155*share),
           V(-.47+.77*share,.173+.53*share,1),EY+.13*EX,shape='bend',on=palm)
    grip=V(.215+.12*share,1.118+.143*raise_+.022*share,.227+.036*share)
    r=degrees(-12+6*raise_,4,14.-16*share)
    canopy=[[.57,.519],[.59,.512],[.665,.419],[.714,.289],[.749,.143],[.76,.0]]
    shell=canopy+[[y-.009,x]for y,x in reversed(canopy)]
    parts=[rod([0,-.074,0],[0,.81,0],.011,STEEL),rod([0,-.085,0],[0,.062,0],.019,BARK),
           turn_part([0,0,0],shell,JADE,detail=10),
           loop([0,.57,0],EY,.52,.016,.017,CREAM,n=10),bead([0,.811,0],.017,GOLD)]
    parts+=line([[.042*(1-cos(a)),-.085-.042*sin(a),0] for a in np.linspace(0,PI,8)],.015,BARK)
    for j in range(10):
        a=j*TAU/10
        parts.append(rod([0,.486,0],[.344*cos(a),.68,.344*sin(a)],.004,STEEL))
    s.grip_tool(1,'Umbrella',parts,grip,r,r=.021)
    s.mark(Feel_rain=.24,Notice=.418,Lift=.631,Share=.799)


def _bench(s):
    u=s.u
    wait=hold(u,.041,.253,.379,.652)
    alert=hold(u,.39,.568,.756,.953)
    hello=hold(u,.536,.711,.804,.991)
    # A fixed palm on the seat edge anchors the torso as the gaze changes sides.
    s.tilt(pitch=-4+12*wait+20*alert-8*hello,turn=-17*wait+18*alert,roll=5*wait-6*alert)
    turn=s.C((0,-.07),(.2,-2.29),(.339,-2.16),(.522,1.628),(.689,1.236),(.93,.64),(1,.57))
    s.eyes(V(turn,1.405+.236*alert,2.51),.94,.135)
    base=np.mean(s.rest,axis=0)
    s.palm(-1,[-.242,.454,base[2]+.081],EZ,-EY,name='Bench slat',solver='plane')
    wrist=s.a.at(84)+V(-.017,.071,-.081)
    wiggle=sin(TAU*(u-.655)*7.2)
    greeting=s.at(V(.263+.049*wiggle,1.109+.012*wiggle,.229))
    p=s.mix(wrist,greeting,hello)+V(.075*sin(PI*hello),.0,.081*sin(PI*hello))
    s.palm(1,p,V(.48*wiggle*hello,-.11+1.11*hello,1.-.84*hello),
           V(.06,-1.+.81*hello,.12+.88*hello),name='Knee and greeting')
    make_gesture(1,s.a,'spread',hello)
    s.mark(Scan=.17,Spot_friend=.486,Lean_in=.564,Wave=.723,Return=.936)


def _rail(s):
    u=s.u
    lean=hold(u,.071,.333,.798,1.)
    left=hold(u,0.,.244,.819,1.)
    right=hold(u,.095,.346,.763,.963)
    follow_fish=wave(u,.253,.798)
    shift=-.042+.081*follow_fish
    s.tilt(.013+.027*lean,shift*lean,.041*lean,
           3+21*lean-3.8*follow_fish,-11*lean+18*follow_fish,3*lean-5*follow_fish)
    s.static([box([0,.963,.349],[1.86,.063,.112],OAK),
              box([0,.897,.35],[1.83,.076,.052],PINE),
              box([0,.238,.35],[1.81,.04,.032],IRON)])
    for k,w in ((-1,left),(1,right)):
        x=k*.691
        s.static([box([x,.436,.35],[.066,.872,.066],PINE),
                  box([x,.057,.35],[.102,.114,.102],IRON),
                  box([x,.777,.35],[.079,.028,.079],GOLD)])
        s.palm(k,[k*.224,.997,.354+.017*k],EZ+.18*k*EX,-EY,on=w,
               solver='plane',name='Railing')
    # Let the gaze follow one bright fish as it crosses the canal.
    s.static([box([0,.014,1.064],[2.94,.026,1.154],ICE)])
    for i in range(7):
        s.static([box([1.20*cos(i*1.81),.028,.62+.111*i],[.176+.035*(i%3),.002,.013],MILK)])
    center=V(-1.3+2.27*wave(u,.045,.958),.068,.881+.124*sin(PI*u))
    fish=[bead([0,0,0],.038,PEACH,2.68,10,degrees(90)),
          bead([0,.009,.026],.032,MILK,1.26,10,degrees(90))]
    for k in PAIR:
        fish.extend([plank([0,0,-.091],[k*.038,0,-.154],.035,.007,RED),
                     bead([k*.021,.012,.069],.006,INK,1.,8)])
    s.prop('Carp',fish,center,degrees(0,89+10*sin(15*PI*u)))
    s.eyes(s.mix([.176,1.218,2.43],center,hold(u,.028,.28,.798,.996)),.887)
    s.mark(Reach=.208,Settle=.365,Track_carp=.576,Look_up=.894)


def _directions(s):
    u=s.u
    straight=hold(u,.024,.268,.42,.638)
    turn=hold(u,.349,.612,.803,.991)
    lead=hold(u,.046,.217,.759,.958)
    corner=hold(u,.198,.381,.68,.878)
    s.tilt(.012+.024*corner,-.028*straight+.048*turn,.019*corner,
           3+5*straight-3*turn,-8+7*straight+33*turn,2*straight-4*turn)
    p=s.path((0,.151,1.083,.262),(.22,.106,1.295,.411),
             (.314,.082,1.348,.474),(.423,.084,1.319,.453),
             (.522,.344,1.339,.415),(.631,.503,1.335,.236),
             (.758,.464,1.308,.226),(.949,.233,.965,.178))
    s.play(1,p,V(.483+.46*turn,.173,.93-1.036*turn),-EY+.083*EZ,
           on=lead,shape=(.005,.95,.975,.969,.62),solver='plane')
    s.play(-1,V(-.158+.081*corner,1.074+.066*corner,.342),
           EZ+.237*EX,EY,shape='bend',on=corner)
    gaze=s.mix([-.827,1.413,1.54],V(2.052*turn,1.519,2.12-1.494*turn),
               hold(u,.019,.214,.606,.838))
    s.look(gaze,.923,.139)
    s.mark(Listen=.04,Straight_ahead=.293,Turn_right=.594,Check_listener=.808)


def _bow(s):
    u=s.u
    ready=hold(u,.019,.231,.803,.995)
    bend=hold(u,.19,.475,.546,.904)
    settle=pulse(u,.523,.117)
    s.tilt(.006+.026*bend,-.014*ready,.071*bend,
           -1.8*ready+35*bend+2.3*settle,-3.2*ready,1.6*ready)
    s.look(V(.175,1.417-1.43*bend,1.733-.809*bend),.69,.105)
    chest=s.a.at(3)+mv(s.a.r[3],[-.006,.041,.115])
    s.palm(1,chest,-EX+.246*EY,mv(s.a.r[3],-EZ),on=ready,name='Heart',solver='plane')
    make_gesture(1,s.a,'bend',ready)
    thigh=s.mix(s.a.at(69),s.a.at(70),.287+.108*bend)+V(-.061,.026,.089)
    s.palm(-1,thigh,-EY+.16*EX,-EZ+.28*EX,on=ready,name='Thigh')
    s.mark(Hand_to_heart=.188,Bow=.386,Hold=.514,Straighten=.807)


def _applause(s):
    u=s.u
    up=hold(u,.022,.226,.811,.99)
    beats=(.269,.371,.467,.583,.736)
    open_=s.C((.108,.165),(.213,.149),(.269,.003),(.323,.108),
              (.371,.004),(.423,.119),(.467,.004),(.529,.146),
              (.583,.003),(.66,.184),(.736,.003),(.838,.126),(.956,.176))
    open_=np.maximum(.0005,follow(open_,.012)-.0038)
    beat=sum(pulse(u,b+.014,.047) for b in beats)
    happy=hold(u,.034,.286,.738,.968)
    s.tilt(.016-.011*happy+.014*beat,.027*sin(1.39*TAU*u)*happy,.006,
           2-7*happy+3.4*beat,4*sin(TAU*u)-3*beat,-3*happy+2.5*beat)
    c=s.at(V(.019+.036*sin(TAU*u),1.241+.054*happy-.025*beat,.338+.047*open_))
    for k in PAIR:
        s.palm(k,c+V(k*open_,k*.011,k*.008),V(-k*.31*open_,.66+.18*k,.74-.18*k),
               -k*EX,on=up,solver='plane',name='Clap')
    s.look(V(.231+.27*sin(PI*u),1.91+.381*happy-.226*beat,2.474),.774)
    s.mark(Look_up=.149,Clap_one=beats[0],Clap_two=beats[1],Clap_three=beats[2],
           Clap_four=beats[3],Final_clap=beats[4],Relax=.922)


def _call(s):
    u=s.u
    call=hold(u,.091,.29,.513,.709)
    hear=hold(u,.539,.695,.82,.982)
    loud=pulse(u,.335,.069)+.89*pulse(u,.475,.061)
    s.tilt(.021+.012*hear-.015*loud,.042*call-.042*hear,-.024*call,
           -5*loud+5*call+12*hear,8*call-19*hear,-2*call-9*hear)
    s.look(V(.783+.469*hear,2.064+.509*loud-.444*hear,2.829),.821)
    for k in PAIR:
        on=hold(u,.031+.027*k,.233+.029*k,.811 if k>0 else .491,.984 if k>0 else .709)
        ear=hear if k>0 else s.zeros
        off=V(k*(.077+.004*loud+.053*ear),-.057+.008*loud+.114*ear,
              .135+.014*loud-.109*ear)
        p=s.a.at(5)+mv(s.a.r[5],off)
        s.palm(k,p,V(k*.154,.33+.72*ear,.893-.79*ear),-k*EX+.361*EZ,
               on=on,name='Cup hands',solver='classic',pole=V(k*.505,-1.,.119))
        make_gesture(k,s.a,'bend',on)
    s.mark(Breathe=.137,Call=.328,Call_again=.477,Listen=.718,Relax=.929)


def _story(s):
    u=s.u
    gather=hold(u,.046,.238,.392,.629)
    fly=hold(u,.404,.686,.788,.994)
    flap=sin(3.42*TAU*(u-.384))
    launch=pulse(u,.467,.077)
    s.tilt(.015+.067*gather-.013*fly,-.04*gather+.042*fly,.018*gather,
           5+9*gather-13*fly-5*launch,-15*gather+19*fly,6*gather-5*fly)
    for k in PAIR:
        w=hold(u,.018,.187,.812+.015*k,.994)
        spread=wave(u,.361,.695)
        p=V(k*(.077+.348*spread)+.024*fly-.068*gather,
            1.138+.306*spread+.022*k+.074*flap*spread,
            .348-.258*spread-.033*k*fly)
        f=V(k*(1.223*spread-.596),.351+.295*spread*flap,.813-.538*spread)
        n=V(-k*.651*(1-spread),.736-1.704*spread,.39*spread)
        s.play(k,p,f,n,shape='spread',on=w,solver='offset')
    s.look(V(-.57+.216*gather+1.304*fly,1.314-.397*gather+.739*fly,.956+.731*fly),
           .861,.147)
    s.mark(Make_a_nest=.222,Flutter=.463,Wings_open=.686,Look_back=.926)


def _coin(s):
    u=s.u
    wish=hold(u,.04,.206,.32,.461)
    load=pulse(u,.468,.078)
    throw=pulse(u,.615,.097)
    s.tilt(.021*wish+.072*load+.016*throw,.041*load-.036*throw,.025*load,
           4+11*wish+9*load-5*throw,-8*wish+14*load-21*throw,4*load-4*throw)
    s.static([cylinder([0,.088,1.021],.301,.176,IRON),
              turn_part([0,0,1.021],[[.126,0],[.126,.24],[.276,.498],[.321,.503],
                        [.339,.472],[.298,.432],[.217,0]],STEEL),
              cylinder([0,.299,1.021],.448,.009,SKY),
              loop([0,.276,1.021],EY,.5,.016,.017,CREAM)])
    p=s.path((0,.16,1.131,.291),(.24,.042,1.282,.304),(.324,.047,1.273,.306),
             (.461,.229,.929,.161),(.505,.229,.955,.212),(.573,.158,1.283,.453),
             (.634,.123,1.341,.48),(.714,.151,1.237,.423),(.96,.229,.961,.185))
    release=.55
    close=1.-wave(u,.516,.603)
    hand=s.hand(1,s.at(p),EY,-EX,form='fruit',r=.026,on=1.-wave(u,.744,.978),
                close=.853*close,name='Wish coin')
    s.a.contacts[1].touch=close
    s.play(-1,[-.024,1.212,.312],EZ+.43*EX,EY,on=wish)
    i=int(round((s.n-1)*release))
    t=np.maximum(0,s.t-s.t[i])
    start=hand[i]
    # Match the coin to the wrist velocity and solve for the water contact.
    v=(hand[i+1]-hand[i-1])*(HZ*.5)
    vy=np.clip(v[1],.68,2.26)
    air=(vy+np.sqrt(vy**2+19.62*(start[1]-.303)))/9.81
    offset=flat(start+v*air)-[0.,1.021]
    offset*=min(1.,.297/max(1.e-6,length(offset)))
    target=V(offset[0],.303,1.021+offset[1])
    q=np.clip(t/air,0,1)
    flight=s.mix(start,target,q)+V(0,4.905*air**2*q*(1-q),0)
    flight[:i]=hand[:i]
    splash=s.t[i]+air
    s.prop('Coin',[disk([0,0,0],EZ,.025,.005,GOLD),
                   loop([0,0,.003],EZ,.022,.003,.003,CREAM)],
           flight,degrees(19+1076*t,-12+31*t),hide=splash)
    for j in range(4):
        age=np.maximum(0,s.t-splash)
        angle=j*2.4
        dur=.206+.047*j
        pos=target+V(cos(angle)*age*.45,4.905*age*(dur-age),sin(angle)*age*.39)
        s.prop('Splash '+str(j+1),[bead([0,0,0],.008,GLASS,1.7,8)],
               pos,show=splash,hide=splash+dur)
        s.prop('Ripple '+str(j+1),[loop([0,0,0],EY,.037+j*.046,.003,.003,MILK)],
               target+[0,.004,0],show=splash+j*.088,hide=splash+.246+j*.091)
    s.eyes(s.mix(flight,target,wave(u,.716,.792)),.91)
    s.mark(Make_a_wish=.25,Swing=.45,Release=i/(s.n-1),Splash=splash/s.d)


def _pinwheel(s):
    u=s.u
    feel=hold(u,.017,.226,.369,.576)
    reach=hold(u,.217,.499,.735,.974)
    gust=hold(u,.394,.54,.616,.78)
    s.tilt(.019-.017*reach+.013*gust,-.041*feel+.038*reach,.018*feel,
           3-7*reach+4*gust,-13*feel+14*reach,5*feel-7*reach+3*gust)
    s.play(-1,[-.395,1.263,.214],EY+.246*EZ,EZ-.11*EX,on=feel,shape='spread')
    p=V(.184+.157*reach-.076*gust,1.023+.416*reach-.043*gust,.258+.016*reach)
    r=degrees(12-17*reach,-20*reach,-8-8*reach+13*gust)
    post=[rod([0,-.104,0],[0,.241,0],.009,OAK),
          rod([0,.226,-.013],[0,.226,.054],.009,GOLD),
          rod([0,-.072,0],[0,.073,0],.018,SKY)]
    stick=s.grip_tool(1,'Pinwheel stick',post,p,r,r=.021)
    rotor=[bead([0,0,.025],.021,SUN,1.,10)]
    for j,tone in enumerate((RED,SKY,LEAF,SUN)):
        rj=degrees(0,0,j*90)
        rotor+=[block(mv(rj,[.021,.058,0]),[.049,.111,.007],tone,rj@degrees(0,-22,9)),
                plank(mv(rj,[0,0,.017]),mv(rj,[-.043,.099,.003]),.031,.009,CREAM),
                plank(mv(rj,[-.043,.097,.003]),mv(rj,[.046,.106,0]),.02,.006,tone)]
    omega=1.1+7.6*reach+9.7*gust
    phase=np.cumsum(omega)/HZ
    hub=stick.point([0,.226,.034])
    s.prop('Paper blades',rotor,hub,stick.rotation@xyz(0,0,phase))
    s.eyes(s.mix([-.623,1.361,.469],hub,wave(u,.198,.401)),.765,.084)
    s.mark(Test_the_wind=.157,Raise=.392,Spin=.579,Lower=.857)


def _gate(s):
    u=s.u
    scan=hold(u,.149,.353,.448,.677)
    open_=wave(u,.449,.758)
    s.tilt(.012+.044*scan,.041*scan,.016*scan,
           4+13*scan-4*open_,6+13*scan-11*open_,-4*scan)
    x,y,z=.337,.963,.355
    for k in PAIR:
        b=k*.385
        s.static([box([b,.446,.668],[.142,.891,.811],STEEL),
                  box([b,.911,.668],[.152,.039,.828],IRON),
                  box([b,.77,.253],[.112,.096,.017],INK)])
        glass=[block([-k*.146,-.008,0],[.273,.351,.02],GLASS),
               block([-k*.146,.172,0],[.273,.023,.026],PINE)]
        s.prop('Gate '+str(k),glass,[k*.306,.673,.621],ry(k*open_*PI*.49))
    s.static([box([x,.94,z],[.134,.036,.166],INK),
              box([x,.957,z],[.113,.011,.142],CREAM),
              loop([x,.963,z],EY,.047,.006,.003,BLUE)])
    for j,tone in enumerate((PEACH,LIME)):
        s.prop(('Standby','Admit')[j],[box([0,0,0],[.075,.03,.008],tone)],
               [.385,.772,.241],show=.412*s.d if j else None,hide=None if j else .412*s.d)
    card=[box([0,0,0],[.082,.005,.123],JADE),
          box([0,.003,.029],[.079,.002,.019],CREAM),
          box([-.019,.004,.005],[.016,.002,.011],GOLD)]
    c=s.mix(s.at(V(.181+.071*open_,1.08+.071*open_,.24)),[x,y+.006,z],scan)
    c+=V(.012,.111,0)*sin(PI*scan)[:,None]
    r=degrees((1.-scan)*(-28+18*open_),-9*(1.-scan),14*(1-scan))
    goal=c+mv(r,[0,.018,-.042])
    pad=s.palm(1,goal,mv(r,EZ),mv(r,-EY),solver='plane',name='Transit card')
    make_gesture(1,s.a,(.087,.125,.214,.268,.85),1.)
    s.prop('Transit card',card,c+pad-goal,r)
    s.eyes(s.mix([x,y,z],[.05,1.48,2.51],wave(u,.43,.752)),.884)
    s.mark(Align=.207,Tap=.374,Accepted=.412,Open=.701,Look_ahead=.82)


def _knock(s):
    u=s.u
    knocks=(.278,.372,.483)
    tap=sum(pulse(u,t,.028) for t in knocks)
    enter=hold(u,.026,.207,.514,.752)
    listen=hold(u,.473,.668,.779,1.)
    weight=min(1.,(s.d/4.11)**1.75)
    s.tilt(.023*enter+.051*listen,-.046*enter-.061*weight*listen,.028*listen,
           4+3*enter+10*listen,-25*enter-16*listen,5*enter+12*weight*listen)
    # Left-hand door, leaving the knuckles and ear visible in three-quarter view.
    s.static([box([-.481,.942,.188],[.052,1.884,.757],OAK),
              box([-.45,1.377,.179],[.008,.675,.539],SAND),
              box([-.45,.534,.179],[.008,.612,.539],BARK),
              disk([-.431,.923,.427],EX,.047,.047,IRON),bead([-.395,.923,.427],.038,GOLD)])
    for k in PAIR:
        s.static([box([-.456,.956,.19+.393*k],[.097,1.91,.058],PINE)])
    p=V(-.308-.075*tap,1.328-.023*tap+.024*sin(11*u),.263+.018*tap)
    s.palm(-1,p,-EX+.13*EY,-EZ,on=enter,name='Knock',solver='offset',
           pole=V(-.28,-1.,-.23))
    make_gesture(-1,s.a,(.90,.957,.975,.976,.976),enter)
    s.eyes(s.mix([-.511,1.355,.193],[-.163,1.185,.527],listen),.779)
    s.mark(Raise_hand=.144,First_knock=knocks[0],Second_knock=knocks[1],
           Third_knock=knocks[2],Listen=.766)


def _welcome(s):
    u=s.u
    open_=hold(u,.081,.333,.476,.648)
    embrace=hold(u,.429,.613,.675,.861)
    weight=hold(u,.056,.298,.684,.944)
    # During descent and rise the pelvis counters the upper body's quick
    # forward pitch. Redistribute it in time and retain both foot contacts.
    z=.49*s.a.root[:,2]+.34*s.a.at(3)[:,2]+.17*s.a.at(5)[:,2]
    s.a.support(back=z-follow(z,.062*s.d))
    s.a.torso(-7*open_+4*embrace,5*open_-8*embrace,4*embrace)
    for k in PAIR:
        p=s.a.at(3)+V(k*(.305+.189*open_-.168*embrace),
                       -.049+.108*open_+.142*embrace+k*.048*embrace,
                       .172+.063*open_+.217*embrace)
        s.palm(k,p,V(k*(.391*open_-.529*embrace),.246,.86),
               V(-k,.12,.6*open_-.692*embrace),on=weight,name='Welcome')
        make_gesture(k,s.a,'bend',weight)
    s.eyes(V(.069-.063*embrace,.816+.072*open_,1.279-.825*embrace),.949)
    s.mark(Notice=.09,Open_arms=.325,Embrace=.614,Rise=.809)


def _kiss(s):
    u=s.u
    lips=hold(u,.072,.284,.351,.54)
    send=hold(u,.313,.603,.711,.941)
    ready=hold(u,.015,.221,.684,.985)
    lean=min(1.,(s.d/3.54)**2.1)
    s.tilt(.016+.012*lips+.015*send,lean*(-.031*lips+.038*send),lean*(.027*lips-.037*send),
           2+lean*(-7*lips+8*send),-9*lips-11*send,5*lips-4*send)
    s.look(V(-.586+.31*send,1.562+.238*send,2.014),.923)
    chest=s.a.at(3)+mv(s.a.r[3],[.016,.041,.119])
    s.palm(-1,chest,EX+.31*EY,-EZ,on=ready,name='Heart',solver='plane')
    make_gesture(-1,s.a,'bend',ready)
    p=s.a.at(5)+mv(s.a.r[5],[.036,-.094,.118])
    hand=s.mix(s.at(V(.19,1.115,.267)),p,lips)
    hand=s.mix(hand,s.at(V(.087,1.402,.477)),send)
    wrist=wave(u,.341,.587)
    s.palm(1,hand,V(-.321+.267*wrist,1.-.762*wrist,.194+.806*wrist),
           V(-.242, .22+.761*wrist,-1.+.934*wrist),on=hold(u,.025,.211,.676,.992),
           name='Send a kiss',solver='offset',pole=V(.559,-1.,.06))
    make_gesture(1,s.a,'spread',ready)
    s.mark(To_lips=.279,Kiss=.348,Send=.56,Goodbye=.818)


def town(action,seed,tempo):
    program={
        'SmellPosy':(_posy,4.58,.235,-.06),
        'PaperGlider':(_glider,3.45,.286,-.216),
        'BlowBubbles':(_bubbles,4.53,.244,-.117),
        'FeedPigeons':(_pigeons,4.23,.292,-.196),
        'ShareUmbrella':(_umbrella,4.97,.249,-.091),
        'BenchWait':(_bench,5.37,.21,-.03),
        'CanalWatch':(_rail,5.93,.262,-.101),
        'GiveDirections':(_directions,4.69,.278,-.132),
        'ThankfulBow':(_bow,3.61,.203,-.037),
        'EncoreClap':(_applause,3.91,.224,-.098),
        'CallAcross':(_call,4.34,.272,-.166),
        'BirdStory':(_story,4.92,.273,-.109),
        'WishingCoin':(_coin,4.27,.282,-.168),
        'CatchTheWind':(_pinwheel,4.64,.235,-.087),
        'TapPass':(_gate,3.67,.237,-.096),
        'KnockAndListen':(_knock,4.11,.251,.046),
        'ChildWelcome':(_welcome,5.4,.299,-.109),
        'FarewellKiss':(_kiss,3.54,.224,-.14),
    }
    fn,time,width,stagger=program[action]
    base=None
    if action=='ChildWelcome':
        from am import retime
        x=generate('squat',level=.527,tempo=.824,width=width,stagger=stagger,hands='free',
                   life=.769,low_life=.67,before=.532,pause=1.993,after=.556,seed=seed)
        base=retime(x,np.linspace(0,(len(x)-1)/HZ,round((len(x)-1)/tempo)+1))
    s=Cue(time,seed,tempo,stance=width,stagger=stagger,seat=action=='BenchWait',base=base)
    fn(s)
    return s.done()


MOVES={'town':town}
