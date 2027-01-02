"""Original AC02 household chores. Props are in metres, with no external assets."""
from art_support import *


def _size(s,v):
    s.stage.scene['objects'][-1]['stretch']=np.asarray(v,float).round(6).tolist()


def _contact(s,mask):
    s.a.targets[-1].touch=mask


def _stool(s):
    z=s.rest[:,2].mean()
    parts=[disk([0,.42,0],EY,.224,.056,OAK),disk([0,.38,0],EY,.181,.024,PINE)]
    for k in PAIR:
        for j in PAIR:
            parts.append(rod([k*.161,0,j*.146],[k*.127,.396,j*.106],.021,BARK))
    s.stage.put(parts,[0,0,z])


def _drop(s,name,path,start,floor,side):
    # Ballistic droplets leave from the actual moving edge, then fall independently.
    i=round((s.n-1)*start)
    p=path[i]
    dt=(s.t-s.t[i]).clip(0.,.32)
    dur=np.sqrt(max(.001,p[1]-floor)*2./9.81)
    s.prop(name,[bead([0,0,0],.006,GLASS,1.53,9)],
           p+V(side*.047*dt,-4.905*dt**2,.039*dt),show=s.t[i],hide=s.t[i]+dur)


def _plate(s):
    u=s.u
    flush=hold(u,.018,.139,.336,.459)
    turn=wave(u,.361,.476)
    tip=wave(u,.413,.622)
    rack=wave(u,.677,.862)
    down=wave(u,.806,.895)
    s.body(.046+.026*flush+.037*down,-.018-.033*rack,.017,
           12+7*flush+4*down,10-11*tip-17*rack,-3+7*rack)
    s.table(.792,.481,1.05,.51)
    s.static([disk([.089,.806,.446],EY,.193,.028,STEEL),
              loop([.089,.846,.446],EY,.195,.015,.082,IRON),
              disk([.089,.838,.446],EY,.18,.006,GLASS),
              rod([.184,.793,.517],[.184,1.259,.517],.019,IRON),
              rod([.184,1.255,.517],[.014,1.255,.396],.018,STEEL),
              rod([.014,1.255,.396],[.014,1.207,.396],.019,IRON),
              disk([.184,1.055,.517],EY,.029,.054,STEEL),
              box([-.245,.811,.416],[.281,.038,.31],JADE)])
    for j in range(4):
        z=.342+.059*j
        for k in PAIR:
            s.static([rod([-.245+.067*k,.83,z],[-.245+.067*k,.923,z],.009,CREAM)])
    lever=s.prop('Tap lever',[rod([0,0,0],[0,0,-.135],.011,STEEL),
                 disk([0,0,-.132],EY,.026,.042,BLUE)],[.184,1.053,.517],degrees(0,-4-31*turn))
    reach=hold(u,.188,.329,.496,.674)
    s.hand(1,s.mix([.287,1.024,.198],lever.point([0,0,-.131]),reach),EY,-EX,
           form='fruit',close=.179+.681*reach,name='Close tap')
    _contact(s,reach)
    c=V(.014+.029*flush*sin(4*TAU*u)-.259*rack,
        1.012+.037*flush+.057*tip+.055*sin(PI*rack)-.143*down,
        .396+.025*cos(3*TAU*u)*flush-.025*rack)
    r=degrees(10+13*flush*sin(2.6*TAU*u)+80*tip,0,7*flush*cos(3*TAU*u))
    shape=[turn_part([0,0,0],[[-.014,0],[-.014,.071],[.013,.114],[.022,.115],[.022,.104],
           [-.005,.068],[-.005,0]],MILK),loop([0,.019,0],EY,.116,.007,.008,BLUE)]
    dish=s.prop('Plate',shape,c,r)
    release=wave(u,.903,.997)
    s.hand(-1,s.mix(dish.point([-.11,.017,0]),[-.302,1.061,.207],release)+V(-.043*sin(PI*release),0,0),
           EY,EX,form='fruit',r=.028,close=.787-.541*release,pole=V(-.813,-.695,-.538),name='Plate rim')
    _contact(s,1-release)
    spout=V(.014,1.207,.396)
    normal=dish.direction(EY)
    level=dot(s.v(spout)-c,normal)/np.maximum(.66,normal[:,1])
    h=level.clip(.031,.209)
    s.prop('Running water',[disk([0,-.5,0],EY,.008,1.,GLASS)],spout,hide=.463*s.d)
    _size(s,V(1-.89*turn,h,1-.89*turn))
    for i in range(7):
        edge=dish.point([.018+.018*sin(i),.02,.108])
        _drop(s,'Drain '+str(i),edge,.508+.022*i,.842,(-1)**i)
    s.eyes(s.mix(c,lever.point([0,0,-.119]),hold(u,.182,.313,.421,.52)),.882,.124)
    s.mark(Rinse=.187,Turn_off_tap=.443,Tilt=.584,Drain=.65,Stand_in_rack=.894)


def _mirror(s):
    u=s.u
    high=1.542
    low=1.041
    first=wave(u,.193,.413)
    second=wave(u,.64,.856)
    step=wave(u,.432,.607)
    press=hold(u,.012,.174,.895,1.)
    lower=first-step+second
    s.body(.026+.112*lower,.032*(2*step-1),.013+.038*lower,
           5+14*lower,-12+21*step,-4+5*lower+3*step)
    s.static([box([0,1.302,.397],[.546,.682,.048],OAK),
              box([0,1.303,.368],[.488,.618,.019],GLASS),
              box([0,.941,.39],[.634,.039,.19],PINE)])
    for k in PAIR:
        s.static([box([.25*k,.463,.408],[.046,.926,.07],BARK),
                  box([.25*k,.019,.408],[.08,.038,.411],PINE)])
    for j,wipe in enumerate((first,second)):
        h=.508*(1.-wipe)+.0008
        s.prop('Condensation '+str(j),[box([0,.5,0],[.209,1,.005],ICE),
               box([.046,.354,-.005],[.057,.049,.004],MILK),
               box([-.026,.708,-.005],[.036,.032,.004],MILK)],[-.105+.21*j,low,.354],
               hide=(.414+.443*j)*s.d)
        _size(s,h)
    x=-.101+.207*step
    y=high-(high-low)*lower
    pivot=s.mix([.253,1.147,.315],V(x,y,.342-.065*sin(PI*step)),press)
    tool=[box([0,0,0],[.222,.021,.023],INK),
          box([0,.009,.012],[.221,.011,.009],JADE),
          rod([0,0,-.009],[0,-.169,-.083],.015,INK),
          rod([0,-.06,-.036],[0,-.161,-.081],.021,JADE)]
    s.tool(1,'Squeegee',tool,pivot,degrees(0,0,-14*(1-press)),axis=unit(EY+.438*EZ),
           grip=[0,-.107,-.056],solver='offset',pole=V(.83,-.496,-.691))
    s.hand(-1,[-.255,1.166,.347],EY,EX,form='fruit',r=.033,close=.65,name='Mirror edge')
    s.eyes(pivot,.831,.073)
    s.mark(Reach_top=.182,Clear_left=.388,Change_lane=.536,Clear_right=.833,Inspect=.975)


def _wring(s):
    u=s.u
    first=hold(u,.147,.328,.392,.524)
    second=hold(u,.501,.693,.733,.866)
    force=first+.839*second
    lift=hold(u,.026,.139,.831,.989)
    angle=(1.066*first-.947*second)
    s.body(.049+.048*force,-.018+.033*angle,.021+.02*force,
           12+12*force-5*lift,12*angle,5*angle)
    s.table(.724,.479,.848,.527)
    s.static([turn_part([.0,.724,.407],[[0,.0],[0,.167],[.159,.216],[.166,.223],
              [.173,.204],[.019,.162],[.019,.0]],PINE),
              disk([0,.777,.407],EY,.17,.009,GLASS),
              loop([0,.893,.407],EY,.223,.014,.018,JADE)])
    c=V(-.017+.028*angle,1.034+.093*lift-.114*force,.361+.04*force)
    half=.185-.056*force
    axis=degrees(0,8*angle,12*angle)
    # Adjacent terry segments share the same torsion field as the wrists.
    for j in range(13):
        x=(j-6)/6.
        p=c+mv(axis,V(half*x,-.025*(1-x*x)*(1-force),0))
        r=axis@xyz(x=angle*x)
        parts=[disk([0,0,0],EX,.034,.039,SKY,16),
               rod([-.019,.026,.019],[.019,.026,.019],.006,CREAM,8),
               rod([-.019,-.007,.032],[.019,-.007,.032],.005,PINE,8),
               rod([-.019,-.033,-.003],[.019,-.033,-.003],.005,CREAM,8)]
        if not 0<j<12:
            parts.append(loop([0,0,0],EX,.037,.007,.016,CREAM,n=16))
        s.prop('Terry '+str(j),parts,p,r)
        _size(s,V(1-.269*force,1-.26*force*(1-x*x),.91-.24*force*(1-x*x)))
    for k in PAIR:
        a=axis@xyz(x=k*angle)
        point=c+mv(axis,V(k*half*.816,-.006*(1.-force),0))
        s.hand(k,point,mv(a,EX),mv(a,-EY),r=.034,mode='auto',close=.722+.248*force,
               pole=V(k*.827,-.657,-.413),name='Twist towel')
    for j in range(10):
        idx=j%5
        p=c+V(.028*sin(j*2.79),-.031,.011*cos(j))
        _drop(s,'Drop '+str(j),p,(.25 if j<5 else .644)+idx*.029,.78,(-1)**j)
    s.eyes(c,.831)
    s.mark(Lift=.133,Twist=.329,Relax=.481,Reverse=.693,Loosen=.853,Lower=.972)


def _iron(s):
    u=s.u
    s.static([box([0,.803,.459],[1.052,.054,.469],MOSS),
              box([.337,.841,.412],[.243,.022,.264],INK),
              box([-.102,.836,.437],[.529,.012,.343],CREAM),
              box([-.102,.844,.404],[.486,.005,.013],SAND),
              block([.079,.836,.632],[.17,.012,.122],CREAM,degrees(0,13)),
              block([.079,.836,.257],[.17,.012,.111],CREAM,degrees(0,-13)),
              disk([.141,.844,.434],EY,.073,.008,MOSS)])
    for k in PAIR:
        s.static([rod([k*.376,.028,.465],[-k*.347,.791,.465],.024,PINE),
                  rod([k*.374,.026,.23],[k*.374,.026,.697],.026,IRON)])
    set_down=wave(u,.041,.228)
    park=wave(u,.782,.951)
    push=hold(u,.224,.397,.442,.568)+.84*hold(u,.546,.693,.732,.843)
    heat=pulse(u,.367,.056)+pulse(u,.67,.051)
    press=set_down-park
    s.body(.044+.054*push,.036-.068*push,.023,13+12*push+4*press,
           16-17*press-21*push,-4+7*push)
    x=.32-.283*press-.135*push
    y=.854-.007*press+.072*(sin(PI*set_down)+sin(PI*park))
    z=.404-.049*press+.127*push+.078*wave(u,.448,.541)*press
    r=degrees(0,-18-36*press-7*push)
    foot=V(x,y,z)
    iron=[box([0,.011,-.021],[.108,.022,.162],STEEL),
          block([0,.011,.058],[.077,.022,.077],STEEL,degrees(0,45)),
          box([0,.036,-.018],[.103,.044,.149],SKY),
          block([0,.035,.053],[.071,.035,.071],SKY,degrees(0,45)),
          rod([0,.046,.051],[0,.101,.025],.016,BLUE),
          rod([0,.101,.025],[0,.101,-.071],.018,BLUE),
          rod([0,.101,-.071],[0,.041,-.084],.016,BLUE),
          disk([0,.061,-.022],EY,.024,.013,INK),disk([0,.066,.024],EY,.009,.016,RED)]
    tool=s.prop('Steam iron',iron,foot,r)
    s.hand(1,tool.point([0,.101,-.022]),tool.direction(EZ),-EY,r=.026,mode='power',
           pole=V(.829,-.443,-.523),name='Iron handle')
    s.palm(-1,V(-.259-.017*push,.849,.301+.005*heat),EZ,-EY,name='Keep fabric taut')
    s.eyes(tool.point([0,.016,.093]),.817,.087)
    for j,t in enumerate((.335,.635)):
        for k in PAIR:
            start=t+.013*k
            dt=(s.t-s.d*start).clip(0,.52)
            v=tool.point([.057*k,.021,.047])[round(start*(s.n-1))]
            s.prop('Steam %d %d'%(j,k),[bead([0,0,0],.012,ICE,1.28,10)],
                   v+V(k*.116*dt,.254*dt,.077*dt),show=start*s.d,hide=start*s.d+.439)
            _size(s,V(1+.9*dt,1.+dt,1.+dt))
    s.mark(Lift=.109,Press=.228,First_pass=.395,Shift=.514,Second_pass=.696,Park=.952)


def _shirt(s):
    u=s.u
    line_y=1.498
    s.static([rod([-.641,line_y,.38],[.641,line_y,.38],.006,BARK)])
    for k in PAIR:
        s.static([rod([k*.582,0,.38],[k*.582,1.561,.38],.019,PINE),
                  rod([k*.582,.027,.143],[k*.582,.027,.632],.027,OAK),
                  bead([k*.582,1.568,.38],.023,GOLD)])
    up=wave(u,.054,.306)
    left=wave(u,.261,.388)
    right=wave(u,.374,.51)
    hem=hold(u,.562,.737,.802,.952)
    s.body(.055-.041*up+.075*hem,-.023*sin(TAU*u),.021*hem,14-19*up+24*hem,
           -11*left+22*right-13*hem,6*left-9*right+5*hem)
    # The line is the final pivot. Left and right clips close at different times.
    dz=.237+.109*up+.024*right
    center=V(.012*sin(PI*up),1.054+.392*up+.026*(left+right),dz)
    sag=(1.-right)*sin(PI*up)
    turn=degrees(-9*(1-up)+4*sag,7*sag,-8*(left-right))
    shirt=[box([0,-.211,.0],[.349,.428,.016],SKY),
           box([0,-.211,-.01],[.018,.411,.005],PINE),
           box([-.098,-.136,-.013],[.087,.076,.009],BLUE),
           box([0,-.407,0],[.349,.02,.019],BLUE)]
    for i in range(5):
        shirt.append(disk([0,-.069-.063*i,-.014],EZ,.006,.006,MILK))
    for k in PAIR:
        shirt.extend([block([k*.221,-.085,0],[.137,.111,.016],SKY,degrees(0,0,-24*k)),
                      block([k*.267,-.105,0],[.02,.113,.019],PINE,degrees(0,0,-24*k)),
                      block([k*.044,-.029,-.016],[.088,.044,.009],MILK,degrees(0,0,29*k))])
    obj=s.prop('Linen shirt',shirt,center,turn)
    for k in PAIR:
        snap=left if k<0 else right
        clip=obj.point([.135*k,-.003,0])
        for half in PAIR:
            angle=half*(5+14*(1-snap))
            s.prop('Clothespin %d %d'%(k,half),[box([0,.005,.006*half],[.021,.076,.011],GOLD)],
                   clip,turn@degrees(angle))
        s.prop('Spring '+str(k),[disk([0,0,0],EX,.011,.025,IRON)],clip,turn)
        side=wave(u,.414+.069*k,.677+.023*k)
        smooth=wave(u,.645,.826)
        leave=wave(u,.821,.992)
        p=obj.point(V(k*(.118+.029*smooth),-.119-.245*smooth,-.028))
        guide=s.mix(clip-.023*EZ,p,side)+V(k*.038*sin(PI*side),0,-.082*sin(PI*side))
        s.hand(k,s.mix(guide,[k*.246,.88,.134],leave),EY,-k*EX,form='fruit',r=.026,
               close=.691-.399*side-.068*leave,pole=V(k*.891,-.535,-.548),name='Pin shoulder and smooth hem')
        _contact(s,np.maximum(1.-side,side*(1.-leave)))
    s.eyes(obj.point(V(-.135+.27*right,-.014-.286*hem,0)),.864,.105)
    s.mark(Lift=.191,Clip_left=.364,Clip_right=.511,Run_down_sides=.72,Straighten=.799,Let_go=.904)


def _toast(s):
    u=s.u
    s.table(.826,.467,.851,.496)
    start=wave(u,.112,.215)
    pop=wave(u,.452,.511)
    knock=pulse(u,.534,.041)
    take=wave(u,.641,.766)
    serve=wave(u,.735,.895)
    peer=hold(u,.209,.376,.443,.556)
    s.body(.054+.042*peer-.031*knock-.023*take+.062*serve,.019-.051*serve,.023,
           12+7*start+14*peer-19*knock-12*take+13*serve,9-7*peer-23*serve,7*peer-7*knock+2*serve)
    toaster=V(.099,.826,.423)
    s.static([box(toaster+[0,.023,0],[.287,.046,.194],INK),
              box(toaster+[0,.115,0],[.261,.17,.164],JADE),
              box(toaster+[0,.2,0],[.266,.012,.174],STEEL),
              box(toaster+[0,.207,0],[.206,.006,.052],COAL),
              box(toaster+[.132,.126,-.032],[.008,.108,.017],DARK),
              disk(toaster+[.064,.106,.084],EZ,.032,.016,INK),
              disk(toaster+[.064,.106,.096],EZ,.023,.009,SAND)])
    lever=toaster+V(.161,.179-.09*start+.09*pop,-.032)
    s.prop('Lever',[box([0,0,0],[.061,.023,.052],INK),box([.011,.013,0],[.043,.005,.042],GOLD)],lever)
    s.prop('Heat light',[disk([0,0,0],EZ,.012,.007,RED)],toaster+[-.074,.116,.085],show=.198*s.d,hide=.462*s.d)
    plate=V(-.149,.832,.361)
    s.static([disk(plate,EY,.123,.012,MILK),loop(plate+.009*EY,EY,.136,.016,.018,BLUE)])
    toast=toaster+V(0,.231-.091*start+.134*pop+.062*pulse(u,.512,.029),0)
    c=s.mix(toast,plate+[0,.026,0],serve)+V(0,.108*take*(1-serve)+.102*sin(PI*serve),-.058*wave(u,.714,.793)*(1-serve))
    r=degrees(90*serve,8*sin(PI*serve),-7*sin(PI*serve))
    slice_=s.prop('Toast',[box([0,-.013,0],[.148,.147,.031],OAK),
                   box([0,.055,0],[.165,.06,.031],OAK),
                   box([0,-.011,.016],[.13,.128,.005],CREAM),
                   box([0,.054,.016],[.141,.047,.005],CREAM),
                   box([0,-.01,-.016],[.128,.132,.005],SAND)],c,r)
    touch=hold(u,.001,.101,.242,.355)
    lift=hold(u,.483,.611,.904,.991)
    wait=V(.246,.97+.089*knock,.212+.041*peer)
    hand=s.mix(wait,lever+V(.003,.038,.0),touch)+V(0,.041*sin(PI*touch),0)
    hand=s.mix(hand,slice_.point([.062,.057,-.014]),lift)+V(0,.091*sin(PI*lift),0)
    s.hand(1,hand,EY,-EX,form='fruit',r=.027,close=.238+.274*touch+.473*lift,
           pole=V(.867,-.564,-.629),name='Push lever and fetch toast')
    _contact(s,np.maximum(touch,lift))
    s.palm(-1,[-.231,.851,.273],EZ,-EY,name='Hold plate')
    s.eyes(s.mix(lever,c,wave(u,.137,.304)),.876,.106)
    s.mark(Push_down=.188,Peer_in=.373,Toast_pops=.503,Grip=.622,Lift=.742,Plate=.898)


def _fold(s):
    u=s.u
    o=V(0,.669,s.rest[:,2].mean())
    s.table(.669,o[2]+.481,.823,.476)
    reach=hold(u,.012,.206,.82,.985)
    fold=wave(u,.217,.57)
    smooth=hold(u,.576,.727,.814,.94)
    s.body(lean=13+20*reach-9*fold-10*wave(u,.844,.982),twist=-4+8*fold,roll=3*sin(TAU*u))
    hinge=o+[0,.008,.441]
    s.static([box(hinge+[0,0,-.078],[.358,.014,.156],JADE),
              box(hinge+[0,.006,-.122],[.358,.005,.017],CREAM)])
    # Integrate a moving bend from the crease to the edge. Each strip
    # keeps its length and the loose edge follows the turning fold.
    end=s.v(hinge)+V(0,.014*fold,0)
    seg=.156/9
    for i in range(9):
        phase=PI*fold+(.48-.104*i)*sin(PI*fold)
        r=degrees(-phase/RAD)
        d=mv(r,[0,0,seg])
        parts=[box([0,0,0],[.358,.014,seg+.001],(SAND if i==7 else JADE))]
        for k in PAIR:
            parts.append(box([.16*k,0,0],[.011,.015,seg+.001],CREAM))
        s.prop('Towel strip '+str(i),parts,end+.5*d,r)
        end=end+d
    s.eyes(end,.835,.119)
    for k in PAIR:
        arrive=hold(u,.015+.017*k,.187+.019*k,.841+.021*k,.978+.013*k)
        wipe=wave(u,.616+.019*k,.836+.017*k)
        edge=end+V(k*(.143-.092*wipe),.008,-.04+.069*fold+.104*wipe)
        p=s.mix(o+[k*.214,.043,.278],edge,arrive)+V(0,.104*sin(PI*arrive)+.008*smooth,0)
        s.palm(k,p,unit(V(-.33*k,0,.936)),-EY,close=.595+.34*fold,
               pole=V(k*.895,-.293,-.756),name='Lift corners and press fold')
        _contact(s,arrive)
    s.mark(Reach_corners=.179,Lift=.277,Fold_over=.405,Align=.578,Press_crease=.814,Rest=.96)


def _vacuum(s):
    u=s.u
    crouch=hold(u,.011,.159,.868,.991)
    lift=hold(u,.192,.339,.715,.868)
    push=wave(u,.337,.524)
    pull=wave(u,.539,.728)
    s.body(.075+.151*crouch-.009*lift,.028-.042*crouch,.041+.046*crouch,
           16+22*crouch+6*push-6*pull,-13*crouch+15*push,4*lift)
    s.static([box([0,.308,.517],[1.118,.382,.565],PINE),
              box([0,.656,.819],[1.121,.798,.142],MOSS),
              box([.278,.561,.484],[.539,.124,.511],MOSS),
              box([.278,.568,.229],[.534,.012,.008],SAND)])
    for k in PAIR:
        for j in PAIR:
            s.static([rod([k*.447,0,.521+j*.213],[k*.447,.142,.521+j*.213],.029,BARK)])
    pivot=V(-.548,.499,.492)
    r=degrees(0,0,29*lift)
    cushion=s.prop('Seat cushion',[box([.271,.062,-.008],[.542,.124,.511],MOSS),
                   box([.271,.069,-.264],[.54,.012,.008],SAND)],pivot,r)
    anchor=cushion.point([.433,.101,-.252])
    left=hold(u,.014,.171,.88,.992)
    s.hand(-1,s.mix([-.232,.894,.173],anchor,left),EY,EX,form='fruit',r=.04,
           close=.219+.48*left,pole=V(-.947,-.461,-.471),name='Lift cushion corner')
    _contact(s,left)
    work=hold(u,.208,.354,.667,.808)
    under=V(-.109-.017*push+.004*pull,.505,.293+.278*push-.265*pull)
    nozzle=s.mix(V(.181,.742-.084*crouch,.191),under,work)+V(0,.109*sin(PI*work),0)
    # The narrow nozzle sits under the raised cushion. The motor and grip
    # clear the upholstery on the other side of the seam.
    housing=[box([0,.012,.021],[.068,.029,.093],IRON),
             rod([0,.023,0],[.122,.172,-.086],.02,INK),
             rod([.111,.152,-.079],[.227,.276,-.157],.057,SKY),
             rod([.185,.237,-.13],[.254,.302,-.163],.061,JADE),
             rod([.166,.223,-.118],[.153,.314,-.102],.014,PINE),
             rod([.153,.314,-.102],[.264,.343,-.178],.018,INK),
             rod([.264,.343,-.178],[.253,.291,-.164],.016,PINE)]
    vac=s.prop('Hand vacuum',housing,nozzle)
    s.hand(1,vac.point([.208,.329,-.141]),unit(V(.111,.029,-.076)),-EY,
           mode='power',pole=V(.901,-.48,-.576),name='Vacuum handle')
    for j in range(8):
        z=.288+.043*j
        pt=V(-.11-.002*j+.012*sin(3*j),.505,z)
        idx=np.flatnonzero((u>.352)&(nozzle[:,2]+.043>=z))
        t=s.t[idx[0]] if len(idx) else .522*s.d
        s.prop('Crumb '+str(j),[bead([0,0,0],.007,GOLD,.733,9)],
               pt+V(0,.021*wave(s.t,t-.055,t),-.018*wave(s.t,t-.055,t)),hide=t+.015)
    s.eyes(s.mix(anchor,nozzle,wave(u,.133,.257)),.813,.084)
    s.mark(Lean_down=.149,Lift_cushion=.313,Vacuum_in=.44,Draw_back=.632,Replace=.873,Stand=.982)


def _bulb(s):
    u=s.u
    bring=wave(u,.039,.294)
    seat=wave(u,.283,.409)
    wind=wave(u,.382,.549)
    reset=wave(u,.538,.626)
    turn=wave(u,.608,.735)
    out=wave(u,.758,.939)
    click=pulse(u,.876,.043)
    s.body(.022+.019*seat+.028*click,.037-.064*seat,.021,
           9-4*bring+6*turn-6*out,11-19*seat+11*out,7*seat-5*out)
    origin=V(-.171,1.242,.37)
    s.static([disk([-.264,.024,.427],EY,.151,.048,INK),
              rod([-.264,.024,.427],[-.264,1.047,.427],.017,PINE),
              rod([-.264,1.047,.427],[-.22,1.242,.37],.017,IRON),
              rod([-.264,.875,.427],[-.264,1.111,.427],.027,JADE),
              disk(origin,EX,.049,.126,INK),
              turn_part(origin,[[.033,.048],[.114,.122],[.125,.123],[.125,.113],[.043,.039]],
                        BLUE,align(EY,EX)),
              loop(origin+.124*EX,EX,.124,.008,.013,GOLD),
              disk(origin+.077*EX,EX,.028,.051,MILK)])
    button=V(-.263,1.031,.393+.009*click)
    s.prop('Switch',[disk([0,0,0],EZ,.014,.023,GOLD)],button)
    angle=-.44*bring+1.045*wind+.907*turn
    center=s.mix([.235,1.022,.211],origin+V(.291-.11*seat-.008*(wind+turn),0,0),bring)
    parts=[disk([-.054,0,0],EX,.019,.055,STEEL),disk([-.025,0,0],EX,.024,.026,MILK)]
    for i in range(4):
        parts.append(loop([-.047-.008*i,0,0],EX,.021,.005,.004,IRON))
    shell=[bead([.014,0,0],.056,MILK,1.143,22,align(EY,EX))]
    r=degrees(angle/RAD,0,-23*(1.-bring))
    bulb=s.prop('Bulb fitting',parts,center,r)
    s.prop('Bulb glass',shell,center,r,hide=.881*s.d)
    s.prop('Warm light',[bead([.014,0,0],.057,SUN,1.143,22,align(EY,EX))],center,r,show=.881*s.d)
    readjust=pulse(u,.582,.038)
    grip=bulb.point([.049,0,0])+V(.016*readjust,0,0)
    guide=s.mix(grip,[.243,.984,.197],out)+V(.079*sin(PI*out),0,-.041*sin(PI*out))
    s.hand(1,guide,mv(degrees((angle-.921*reset)/RAD),EY),-EX,form='fruit',r=.046,
           close=.817-.377*readjust-.63*out,pole=V(.963,-.546,-.206),name='Screw in bulb')
    _contact(s,(1-out)*(1-readjust))
    s.hand(-1,button+V(0,.048*(1-out),-.009),EY,EX,form='fruit',r=.027,
           close=.677+.202*click,pole=V(-.872,-.56,-.565),name='Steady lamp and switch on')
    s.eyes(s.mix(center,button,hold(u,.705,.811,.884,.996)),.853,.092)
    s.mark(Raise=.21,Seat_thread=.393,Turn=.495,Regrip=.582,Tighten=.71,Switch_on=.877)


def _lace(s):
    u=s.u
    base=V(0,.655,s.rest[:,2].mean()+.427)
    s.table(base[1],base[2]+.074,.805,.506)
    boot=[box([0,.016,0],[.134,.032,.217],INK),
          disk([0,.016,.106],EY,.067,.032,INK),
          box([0,.052,.009],[.127,.053,.213],BARK),
          bead([0,.053,.107],.064,BARK,.482),
          box([0,.104,.033],[.085,.063,.16],OAK),
          box([0,.095,-.074],[.13,.146,.066],BARK),
          box([0,.167,-.074],[.132,.022,.068],JADE)]
    s.stage.put(boot,base)
    gather=hold(u,.018,.173,.779,.911)
    snug=wave(u,.228,.492)
    tug=hold(u,.469,.628,.711,.865)
    s.body(lean=12+16*gather-12*snug-8*tug+10*wave(u,.758,.962),
           twist=7*sin(TAU*u),roll=4*sin(TAU*u)*gather)
    for k in PAIR:
        wall=base+V(k*(.057-.013*snug),.114,.023)
        s.prop('Boot quarter '+str(k),[box([0,0,0],[.024,.082,.159],BARK),
               box([0,.039,.004],[.025,.009,.152],PLUM)],wall,degrees(16))
        for i in range(4):
            h=base+V(k*(.048-.012*snug),.174-.011*i,-.04+.038*i)
            s.prop('Eyelet %d %d'%(k,i),[loop([0,0,0],EY,.008,.004,.005,GOLD,n=12)],h)
            if i<3:
                other=base+V(-k*(.048-.012*snug),.163-.011*i,-.002+.038*i)
                s.rope('Laced %d %d'%(k,i),h+V(0,.004,.0),other+V(0,.005,.0),.0035,CREAM)
        eye=base+V(k*(.048-.012*snug),.176,-.04)
        raise_lace=hold(u,.188+.012*k,.374+.017*k,.736+.012*k,.893+.012*k)
        finish=wave(u,.723,.883)
        point=base+V(k*(.124+.065*raise_lace+.083*tug+.047*finish),
                     .026+.213*raise_lace+.031*tug,-.046-.031*raise_lace+.046*k*snug)
        previous=eye
        for i in range(1,5):
            v=i/4.
            # Excess cord hangs under gravity until the pull straightens it.
            mid=eye+(point-eye)*v+V(.013*k*sin(PI*v)*(1.-raise_lace),
                      -(.021+.038*(1.-tug))*sin(PI*v),.031*sin(PI*v)*(1.-tug))
            s.rope('Shoelace %d %d'%(k,i),previous,mid,.004,CREAM)
            previous=mid
        s.prop('Lace tip '+str(k),[rod([0,.005,0],[0,-.024,0],.0044,GOLD)],point)
        grip=hold(u,.008,.17+.01*k,.902,.991)
        away=base+[.22*k,.089,-.119]
        p=s.mix(away,point+V(.004*k,.01,0),grip)+V(0,.069*sin(PI*grip),0)
        s.hand(k,p,EY,-k*EX,form='fruit',r=.026,close=.221+.569*grip,
               pole=V(k*.863,-.377,-.536),name='Tighten laces')
        _contact(s,grip)
    s.eyes(base+V(.051*sin(TAU*u),.134,.016),.836)
    s.mark(Take_ends=.176,Lift_slack=.329,Draw_tight=.477,Set_tension=.655,Lower_ends=.894)


def _battery(s):
    u=s.u
    o=V(0,.681,s.rest[:,2].mean()+.401)
    s.table(o[1],o[2]+.093,.851,.483)
    s.static([box(o+[.013,.009,0],[.59,.018,.29],MOSS),
              box(o+[0,.041,0],[.229,.046,.155],BLUE),
              box(o+[0,.064,0],[.188,.016,.131],INK)])
    for k in PAIR:
        s.static([box(o+[k*.103,.079,0],[.023,.039,.153],BLUE),
                  box(o+[0,.079,k*.069],[.185,.039,.015],BLUE)])
    a=hold(u,.091,.216,.776,.923)
    open_=106*a
    remove=wave(u,.296,.448)
    insert=wave(u,.569,.732)
    body=hold(u,.05,.199,.839,.975)
    s.body(lean=12+12*body-6*sin(PI*remove)-5*sin(PI*insert),
           twist=-9*a+19*(remove-insert),roll=4-8*(remove-insert))
    lid=s.prop('Battery door',[box([0,0,-.076],[.224,.013,.15],BLUE),
               box([0,.009,-.131],[.079,.012,.021],GOLD)],o+[0,.105,.076],degrees(open_))
    left=hold(u,.013,.082,.931,.994)
    p=s.mix(o+[-.189,.087,-.096],lid.point([-.071,.016,-.129]),left)
    s.hand(-1,p,EY,EX,form='fruit',r=.028,close=.239+.511*left,pole=V(-.794,-.326,-.538),
           name='Open and close battery door')
    _contact(s,left)
    def cell(tone):
        return [disk([0,0,0],EZ,.018,.095,tone),disk([0,0,.046],EZ,.019,.012,SAND),
                disk([0,0,.053],EZ,.009,.006,STEEL),disk([0,0,-.047],EZ,.018,.006,STEEL)]
    s.stage.put(cell(STEEL),o+[-.047,.09,0])
    socket=o+[.031,.09,0]
    spent=s.mix(socket,o+[.229,.036,.051],remove)+V(0,.105*sin(PI*remove),0)
    fresh=s.mix(o+[.213,.036,-.073],socket,insert)+V(0,.117*sin(PI*insert),0)
    s.prop('Spent battery',cell(IRON),spent,degrees(-22*sin(PI*remove)))
    s.prop('Fresh battery',cell(GOLD),fresh,degrees(26*sin(PI*insert)))
    get=hold(u,.148,.274,.751,.887)
    switch=wave(u,.461,.554)
    p=s.mix(spent,fresh,switch)+V(0,.018+.074*sin(PI*switch),0)
    hand=s.mix(o+[.237,.082,-.098],p,get)+V(0,.082*sin(PI*get),0)
    s.hand(1,hand,EY,-EX,form='fruit',r=.026,close=.19+.623*get-.479*sin(PI*switch),
           pole=V(.924,-.207,-.433),name='Replace battery')
    _contact(s,get*(1.-sin(PI*switch)))
    s.eyes(s.mix(lid.point([0,0,-.077]),p,hold(u,.127,.213,.752,.846)),.839,.104)
    s.mark(Open=.212,Lift_old=.307,Set_aside=.452,Pick_new=.562,Insert=.735,Shut=.926)


def _oven(s):
    u=s.u
    s.table(.819,.619,.873,.782)
    center=V(0,.819,.664)
    s.static([box(center+[0,.039,0],[.565,.078,.334],INK),
              box(center+[0,.313,0],[.565,.073,.334],JADE),
              box(center+[0,.175,.15],[.559,.282,.03],INK),
              box([0,.829,.351],[.419,.02,.227],OAK)])
    for k in PAIR:
        s.static([box(center+[k*.258,.178,0],[.049,.203,.33],JADE),
                  box(center+[k*.216,.115,-.038],[.034,.014,.319],STEEL),
                  disk(center+[k*.204,.314,-.176],EZ,.023,.027,GOLD),
                  box([k*.153,.843,.351],[.045,.013,.224],BARK)])
    open_=wave(u,.113,.387)
    take=wave(u,.539,.79)
    lift=hold(u,.509,.598,.684,.868)
    s.body(.062+.042*take-.031*open_,.027*(1.-open_),.036+.017*take,
           14-9*open_+15*wave(u,.367,.503)-9*lift+7*take,12-12*open_,3-3*take)
    hinge=V(0,1.101,.482)
    door=[box([0,-.102,0],[.549,.206,.019],BLUE),
          box([0,-.102,-.01],[.451,.141,.007],GLASS),
          rod([-.217,-.169,-.063],[.217,-.169,-.063],.017,INK)]
    for k in PAIR:
        door.append(rod([k*.187,-.169,0],[k*.187,-.169,-.064],.014,IRON))
    lid=s.prop('Lift door',door,hinge,degrees(113*open_))
    # The linked shelf draws the handles forward only after the door moves.
    shelf=V(0,.948,.654-.078*open_)
    s.prop('Sliding shelf',[box([k*.196,0,0],[.039,.014,.238],STEEL) for k in PAIR]+
           [box([0,-.004,.108],[.396,.008,.018],IRON)],shelf)
    p=V(0,.966+.059*lift-.105*wave(u,.692,.863),.654-.078*open_-.225*take)
    tray=[box([0,.0,0],[.425,.022,.204],IRON)]
    for k in PAIR:
        tray.extend([box([0,.012,.096*k],[.417,.023,.012],STEEL),
                     box([k*.201,.013,0],[.018,.03,.199],STEEL),
                     rod([k*.164,.0,-.087],[k*.164,.0,-.136],.013,BARK),
                     rod([k*.112,0,-.135],[k*.216,0,-.135],.018,OAK)])
    for i in range(4):
        for j in PAIR:
            x=(i-1.5)*.089;z=j*.042
            tray.append(disk([x,.021,z],EY,.037,.018,GOLD,14))
            for n in range(3):
                tray.append(bead([x+.019*cos(n*TAU/3),.031,z+.019*sin(n*TAU/3)],.004,BARK,.7,7))
    dish=s.prop('Biscuit tray',tray,p)
    for k in PAIR:
        door_hold=hold(u,.006,.09,.391,.477) if k==1 else s.zeros
        grip=hold(u,.34+.038*k,.513,.888,.99)
        wait=V(.289*k,.982,.173)
        through=s.mix(wait,lid.point([.113,-.169,-.062]),door_hold)
        move=s.mix(through,dish.point([k*.163,0,-.135]),grip)+V(0,.068*sin(PI*grip),-.018*sin(PI*grip))
        s.hand(k,move,EX,-EY,mode='power',close=.246+.661*np.maximum(door_hold,hold(u,.414,.528,.86,.908))+.14*wave(u,.926,.987),
               pole=V(k*.901,-.629,-.428),name='Open oven and pull tray' if k>0 else 'Lift tray')
        _contact(s,np.maximum(door_hold,grip))
    s.eyes(s.mix(lid.point([0,-.142,0]),p,wave(u,.235,.465)),.866,.127)
    s.mark(Open_door=.241,Find_handles=.505,Draw_out=.632,Rest_on_trivet=.865,Release=.952)


_ACTIONS={
    'RinsePlate':(6.19,_plate,False),
    'ClearMirror':(5.43,_mirror,False),
    'WringTowel':(5.35,_wring,False),
    'SteamIron':(6.39,_iron,False),
    'HangShirt':(5.93,_shirt,False),
    'MakeToast':(6.76,_toast,False),
    'FoldTowel':(5.72,_fold,True),
    'VacuumSeat':(6.44,_vacuum,False),
    'FitBulb':(6.12,_bulb,False),
    'TightenLaces':(5.69,_lace,True),
    'SwapCell':(7.27,_battery,True),
    'BakeTray':(6.88,_oven,False),
}


def house(action,seed,tempo):
    seconds,build,seated=_ACTIONS[action]
    s=Shot(seconds/tempo,seed,.276,-.113,seat=seated,env=dict(blocks=[],objects=[]))
    if seated:_stool(s)
    build(s)
    return s.done()


MOVES={'house':house}
