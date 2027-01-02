"""At home. All contacts and articulated objects use the actor's clock and metric rig."""
from art_support import *


def _scale(s,values):
    s.stage.scene['objects'][-1]['stretch']=np.asarray(values,float).round(6).tolist()


def _seat(s,sofa=False):
    # Use the sitting generator's pelvis and feet, with the same .448 m seat.
    z=s.rest[:,2].mean()
    o=V(0,0,z)
    if sofa:
        parts=[box([0,.271,-.049],[1.034,.258,.602],PINE),
               box([0,.387,-.022],[.861,.122,.562],MOSS),
               box([0,.336,.25],[.836,.012,.021],SAND),
               block([0,.676,-.31],[.985,.718,.163],PINE,degrees(-9)),
               block([0,.739,-.21],[.838,.569,.154],MOSS,degrees(-9))]
        for sign in PAIR:
            parts+=[box([sign*.465,.463,-.03],[.118,.349,.59],PINE),
                    box([sign*.465,.632,-.03],[.123,.041,.593],MOSS),
                    box([sign*.441,.653,-.02],[.011,.006,.566],SAND)]
            for k in PAIR:
                parts.append(rod([sign*.435,0,.22*k-.056],[sign*.403,.164,.203*k-.056],.031,BARK))
        s.stage.put(parts,o)
    else:
        parts=[disk([0,.419,0],EY,.231,.058,OAK),disk([0,.382,0],EY,.19,.024,PINE)]
        for k in PAIR:
            for j in PAIR:
                parts.append(rod([k*.158,0,j*.137],[k*.126,.395,j*.115],.022,BARK))
        s.stage.put(parts,o)
    return o


def _sofa(seconds,seed):
    s=Shot(seconds,seed,seat=True,env=dict(blocks=[],objects=[]))
    return s,_seat(s,True)


def _face(s,point):
    return s.a.at(5)+mv(s.a.r[5],point)


def _cushion(tone,trim):
    # Round piped upholstery with a depressed button and a stitched rosette.
    half=[[0,.187],[.013,.186],[.044,.169],[.064,.127],[.078,.064],[.074,.0]]
    profile=[[-h,r] for h,r in reversed(half[1:])]+half
    parts=[turn_part([0,0,0],profile,tone,ID,32),
           loop([0,0,0],EY,.19,.007,.009,trim,n=36)]
    for k in PAIR:
        parts.append(disk([0,k*.076,0],EY,.023,.009,trim))
        for j in range(6):
            p=TAU*j/6
            parts.append(block([.062*sin(p),k*.076,.062*cos(p)],[.016,.005,.042],trim,
                               degrees(-7*k,p/RAD,0)))
    return parts


def _curtains(s):
    u=s.u
    reach=hold(u,.03,.266,.686,.958)
    pull=wave(u,.278,.636)
    peek=hold(u,.55,.83,.9,1.14)
    s.body(.031-.018*pull+.029*peek,.039*sin(TAU*u)-.02*peek,.015-.021*peek,
           5+6*reach-9*pull+13*peek,5-12*pull+15*peek,2*sin(TAU*u)-5*peek)
    s.static([rod([-.677,1.824,.358],[.677,1.824,.358],.014,BARK),
              box([0,.736,.49],[1.342,.049,.181],OAK),
              box([0,1.784,.525],[1.278,.048,.052],OAK),
              box([0,1.269,.526],[.026,1.032,.036],SAND),
              box([0,1.227,.526],[1.231,.023,.035],SAND)])
    for k in PAIR:
        s.static([box([k*.614,1.266,.526],[.051,1.037,.059],OAK),
                  bead([.684*k,1.824,.358],.028,GOLD)])
        # Each pair of panels folds at a shared ridge. Preserve the fabric
        # length as the heading bunches, including the moving lower hem.
        tug=wave(u,.262+.019*k,.632+.021*k)
        tug+=.014*pulse(u,.671+.017*k,.035)-.009*pulse(u,.727+.018*k,.037)
        x=.006+.343*tug
        span=(.613-x)/10.
        pleat=np.sqrt(.066**2-span**2)
        for j in range(10):
            c=V(k*(x+span*(j+.5)),1.251,.367+.5*pleat)
            angle=-k*((-1)**j)*np.arctan2(pleat,span)
            dye=JADE if (j%2==0) else PINE
            parts=[box([0,0,0],[.067,1.079,.009],dye),
                   box([0,-.485,0],[.067,.024,.011],SAND),
                   box([0,.48,0],[.067,.013,.011],GOLD)]
            if not j%2:
                parts.append(loop([-.033*k,.562,0],EX,.032,.008,.01,GOLD,n=12))
            s.prop('Pleat %d %d'%(k,j),parts,c,ry(angle))
        s.prop('Leading edge '+str(k),[rod([0,-.53,0],[0,.538,0],.014,CREAM)],
               V(k*x,1.25,.365))
        grip=V(k*(x+.018),1.294+.053*k-.022*tug,.362)
        mount=hold(u,.031+.014*k,.239+.012*k,.691+.009*k,.954+.017*k)
        s.hand(k,s.mix(V(k*.234,.916+.071*peek,.137+.089*peek),grip,mount),
               axis=EY,close=.18+.78*hold(u,.176,.244,.688,.784),name='Curtain edge')
        s.a.targets[-1].touch=mount
    s.eyes(s.mix([0,1.342,.395],V(.77*peek-.18,1.547,.986+.956*peek),wave(u,.353,.642)),.83,.116)
    s.mark(Find_seam=.184,Grip=.257,Draw_apart=.472,Release=.713,Look_out=.875)


def _headset(s,o):
    u=s.u
    fit=hold(u,.026,.279,.505,.856)
    sink=wave(u,.353,.764)
    rhythm=TAU*(2.9*u+.37*u*u)
    groove=wave(u,.323,.605)
    s.body(lean=5+4*fit-18*sink+3.1*groove*sin(rhythm),
           twist=6*fit-9*sink+5*groove*cos(.47*rhythm),roll=4*fit+6*groove*sin(.509*rhythm))
    s.eyes(o+V(-.24+.45*sink,.817+.481*sink+.181*groove*sin(rhythm-.55),1.44),.721)
    r=s.a.r[5]
    hub=_face(s,[0,.031,.011])
    band=[V(.109*sin(a),.139*cos(a),0) for a in np.linspace(-PI/2,PI/2,15)]
    s.prop('Headband',line(band,.012,INK)+line(band[5:10],.018,BARK),hub,r)
    for k in PAIR:
        press=hold(u,.218+.031*k,.322+.019*k,.422+.038*k,.476+.053*k)
        center=hub+mv(r,V(k*(.109-.005*press),-.01+.008*press,.002))
        parts=[disk([-k*.017,0,0],EX,.064,.029,INK),
               disk([k*.008,0,0],EX,.06,.027,BLUE),
               loop([k*.024,0,0],EX,.049,.005,.007,GOLD),
               disk([k*.025,0,0],EX,.022,.006,SKY)]
        cup=s.prop('Ear cup '+str(k),parts,center,r)
        touch=hold(u,.032+.019*k,.27+.02*k,.544+.084*k,.865+.062*k)
        p=cup.point([k*.027,0,.002])
        rest=o+V(k*.165,.574+.003*groove*sin(rhythm+.79*k),.33)
        arc=sin(PI*touch)
        goal=s.mix(rest,p,touch)+V(k*.101*arc,.037*arc,.065*arc)
        s.palm(k,goal,s.mix(EZ,EY,touch),s.mix(-EY,-k*EX,touch),pole=V(k*.966,-.62,-.377),
             name='Adjust headphone')
        s.a.targets[-1].touch=touch
    s.mark(Lift_hands=.09,Seat_ear_cups=.322,Listen=.525,Lean_back=.736,Nod=.856)


def _fluff(s,o):
    u=s.u
    tap1=pulse(u,.293,.043)
    tap2=pulse(u,.536,.04)
    smooth_it=hold(u,.642,.782,.899,1.04)
    press=tap1+.91*tap2+.28*smooth_it
    brace=hold(u,.044,.21,.832,.987)
    s.body(lean=7+9*brace+3.7*press,twist=6-12*brace+10*smooth_it,roll=-4+7*press)
    rebound=.097*pulse(u,.361,.054)+.089*pulse(u,.605,.058)
    thickness=1-.34*press+rebound
    c=o+V(.0,.562+.078*thickness,.246)
    s.prop('Cushion',_cushion(PEACH,CREAM),c)
    _scale(s,V(1.144+.061*press,thickness,.856+.047*press))
    left=c+V(-.168-.009*press,.047*thickness,-.011)
    s.palm(-1,left,unit(V(.658,0,.901)),unit(V(.53,-1.,0.)),name='Brace cushion')
    height=s.C((0,.053),(.167,.176),(.287,.0),(.309,.0),(.426,.146),(.526,0),(.55,0),(.664,.079),(.743,.002),(.939,0),(1,.024))
    apex=c+V(.075-.116*wave(u,.551,.758)+.155*wave(u,.75,.97),
             .072*thickness+height,.022+.034*sin(TAU*u*2))
    s.palm(1,apex,V(-.49,0,.895),-EY,pole=V(.87,-.42,-.382),name='Pat and smooth')
    s.a.targets[-1].touch=(height<.004).astype(float)
    s.eyes(c+V(.048+.049*sin(TAU*u),.04,.057),.828)
    s.mark(Lift=.167,First_pat=.293,Second_pat=.536,Smooth=.793,Release=.954)


def _balloon(s):
    u=s.u
    mouth=hold(u,.031,.213,.763,.976)
    inhale=pulse(u,.201,.054)+pulse(u,.512,.052)
    blow=hold(u,.205,.325,.435,.519)+hold(u,.506,.61,.719,.803)
    check=wave(u,.763,.978)
    s.body(.036-.016*inhale+.023*blow,.014*sin(TAU*u),.018-.011*blow,
           5-8*inhale+6*blow-9*check,6-12*mouth+14*check,3*check)
    s.eyes(V(-.067+.176*check,1.151+.218*mouth,.927-.41*check),.641)
    grow=.513*wave(u,.232,.464)+.487*wave(u,.537,.763)
    radius=.046+.097*grow
    lengthwise=.075+.089*grow
    nozzle=s.mix(V(.038+.041*check,1.083+.09*check,.208-.018*check),
                 _face(s,[0,-.041,.086]),mouth)
    orient=degrees(23-26*mouth-31*check,4-8*mouth+15*check)
    neck=s.prop('Balloon neck',[rod([0,0,0],[0,0,.104],.012,RED),
                loop([0,0,.002],EZ,.017,.005,.009,PEACH)],nozzle,orient)
    c=neck.point(V(0,0,.082+lengthwise))
    r=orient@degrees(90)
    s.prop('Balloon',[bead([0,0,0],.143,RED,1.,32),
           bead([-.074,.067,.092],.018,CREAM,1.48,14)],c,r)
    _scale(s,V(radius/.143,lengthwise/.143,radius/.143))
    grip=neck.point([.013,0,.052])
    s.hand(1,grip,unit(EY+.55*EZ),-EX,solver="offset",form='fruit',close=.706+.155*check,
           r=.027,pole=V(.943,-.533,-.133),name='Pinch neck')
    support=c+mv(orient,V(-.54*radius,-.66*radius,-.505*lengthwise))
    s.palm(-1,support,EZ,unit(V(.54,.66,.505)),solver='plane',pole=V(-.79,-.82,-.44),name='Support balloon')
    s.mark(Seal_lips=.216,First_breath=.335,Inhale=.512,Second_breath=.657,Inspect=.918)



def _channel(s,o):
    u=s.u
    raise_arm=hold(u,.047,.292,.723,.952)
    search=hold(u,.339,.523,.651,.824)
    settle=wave(u,.71,.969)
    press=pulse(u,.308,.039)+pulse(u,.605,.033)
    s.body(lean=-8+12*raise_arm+14*search-3*settle,twist=5-14*raise_arm-4*search,roll=-3-6*search)
    screen=o+V(-.16+.315*search,1.037+.165*search,2.69)
    s.eyes(s.mix(o+[.187,.644,.319],screen,wave(u,.037,.217)),.821,.096)
    hand=o+V(.206-.084*raise_arm-.097*search,.662+.169*raise_arm+.084*search-.009*press,
             .274+.111*raise_arm+.143*search)
    r=degrees(8-18*raise_arm-3*search+2.8*press,-13+6*raise_arm+11*search,7-13*search)
    parts=[box([0,0,.028],[.056,.027,.197],INK),
           box([0,.014,.031],[.047,.006,.171],IRON),
           disk([0,.019,.041],EY,.019,.006,SKY),
           disk([0,.023,.041],EY,.01,.006,JADE),
           disk([-.012,.019,.103],EY,.007,.005,RED)]
    parts+=[box([.014*k,.02,.072+.012*j],[.017,.005,.007],MILK) for k in PAIR for j in range(2)]
    remote=s.tool(1,'Remote',parts,hand,r,axis=unit(EY+.45*EZ),normal=-EX,form='fruit',r=.03,
                  close=.659+.236*press,pole=V(.849,-.767,-.332))
    for j,at in enumerate((.307,.603)):
        s.prop('Signal '+str(j),[disk([0,0,0],EZ,.008,.006,RED)],remote.point([0,0,.129]),r,
               show=(at-.021)*s.d,hide=(at+.028)*s.d)
    s.palm(-1,o+V(-.167-.027*search,.554+.002*raise_arm,.348+.027*search),name='Rest on knee')
    s.mark(Aim=.242,Press=.308,Lean_forward=.501,Change_channel=.605,Settle=.91)


def _fan(s):
    u=s.u
    up=hold(u,.032,.224,.811,.983)
    lower=wave(u,.431,.594)
    work=hold(u,.128,.24,.782,.891)
    cycles=s.C((0,0),(.147,.08),(.44,2.53),(.517,2.73),(.808,5.47),(.946,5.72),(1,5.72))
    phi=TAU*cycles
    stroke=sin(phi)*work
    lead=sin(phi+.74)*work
    touch_hair=hold(u,.269,.477,.726,.956)
    s.body(.027+.022*lower,-.042*up,.012,5-9*up-3*touch_hair+1.2*stroke,
           -12*up-6*touch_hair+3*lead,3+7*touch_hair)
    s.eyes(V(-.37-.24*lower,1.362+.366*up,.93),.711)
    r=degrees(32-25*up+23*stroke,7-34*up+9*lower,13*up+7*lower-8*lead)
    center=V(.245-.035*up+.097*lower*up+.014*lead, .946+.258*up-.136*up*lower+.038*lead,
             .136+.16*up+.053*lead-.068*lower*up)
    parts=[rod([0,-.085,0],[0,.19,0],.013,OAK),
           disk([0,.203,0],EZ,.114,.011,CREAM),
           loop([0,.203,0],EZ,.118,.008,.013,PINE),
           disk([.014,.234,-.007],EZ,.039,.004,PEACH),
           disk([.014,.234,.007],EZ,.039,.004,PEACH)]
    for k in range(-4,5):
        a=.235*k
        v=V(.108*sin(a),.203+.108*cos(a),.009)
        parts.append(rod([0,.093,.009],v,.0026,OAK,7))
    parts.extend([disk([0,-.06,0],EY,.016,.02,JADE),disk([0,.062,0],EY,.016,.011,JADE)])
    s.tool(1,'Summer fan',parts,center,r,close=.894,pole=V(.86,-.607,-.35))
    temple=_face(s,V(-.096,.035+.02*touch_hair,.046))
    s.hand(-1,s.mix([-.226,.886,.156],temple,touch_hair),EY,EX,form='fruit',r=.026,
           close=.167+.389*touch_hair,pole=V(-.911,-.602,-.204),name='Sweep hair back')
    s.a.targets[-1].touch=touch_hair
    s.mark(Raise_fan=.178,Fan_cheeks=.338,Brush_hair=.455,Fan_neck=.681,Rest=.964)


def _hug(s,o):
    u=s.u
    lift=wave(u,.112,.492)
    squeeze=hold(u,.387,.56,.65,.846)
    relax=wave(u,.598,.923)
    tilt=hold(u,.33,.528,.734,.984)
    s.body(lean=12+6*pulse(u,.164,.079)-12*lift+6*squeeze-17*relax,
           twist=-4+12*lift-6*relax,roll=-3+12*tilt-5*relax)
    s.eyes(o+V(-.178+.347*relax,.624+.174*lift+.342*relax,.426+.955*relax),.637)
    s.a.r[5]=s.a.r[5]@degrees(3*tilt,4*tilt,12*tilt)
    r=degrees(16+63*lift-12*relax,-4*lift,-8*tilt)
    thickness=1-.198*squeeze-.092*relax
    c=o+V(.004*tilt,.655+.149*lift-.028*relax,
           .264+.065*sin(PI*lift)-.042*lift-.049*relax-.023*squeeze)
    cushion=s.prop('Throw pillow',_cushion(SKY,CREAM),c,r)
    _scale(s,V(.971+.014*squeeze,thickness,.911))
    for k in PAIR:
        wrap=wave(u,.219+.053*k,.57+.042*k)
        # Keep the wrists outside the broad side while the palms slide around the front.
        hit=cushion.point(V(k*(.172-.046*wrap),(.049+.021*wrap)*thickness,k*.043*wrap))
        palm=s.mix(-k*EX,-EZ,wrap)
        fingers=s.mix(EZ,-k*EX,wrap)
        s.palm(k,hit,fingers,palm,solver="plane",pole=V(k*.973,-.654,.351),name='Wrap pillow')
    s.mark(Gather=.168,Lift=.34,Embrace=.555,Exhale=.742,Rest=.919)


def _sneeze(s):
    u=s.u
    reach=hold(u,.014,.162,.239,.404)
    cover=hold(u,.211,.448,.766,.966)
    intake=pulse(u,.489,.071)
    hitch=pulse(u,.611,.052)
    recover=pulse(u,.753,.068)
    s.table(.844,.517,.831,.456)
    boxpos=V(.026,.893,.365)
    s.static([box(boxpos,[.221,.098,.133],JADE),box(boxpos+[0,.046,0],[.223,.011,.135],CREAM),
              box(boxpos+[0,.053,0],[.127,.004,.029],INK),box(boxpos+[0,.0,-.067],[.113,.023,.004],SAND)])
    s.body(.053+.031*reach-.033*intake+.095*hitch,.024*reach-.033*hitch,
           .023+.037*hitch,9+11*reach-19*intake+25*hitch+5*recover,
           -8*reach+6*intake-10*hitch,-4*intake+7*hitch)
    s.eyes(s.mix(boxpos,V(.146,1.266+.593*intake-.483*hitch,.812),wave(u,.197,.387)),.743,.067)
    s.a.r[5]=s.a.r[5]@degrees(-5*intake+11*hitch,0,0)
    lift=wave(u,.167,.371)
    first=boxpos+V(.017,.095+.126*lift,-.012-.043*lift)
    tissue=s.mix(first,_face(s,[0,-.014,.111]),wave(u,.229,.445))
    tissue=s.mix(tissue,[.164,1.106,.271],wave(u,.776,.984))
    r=degrees(-13+9*cover,9-16*cover,7+19*lift-23*cover)
    sheet=[box([0,0,0],[.112,.094,.008],MILK),
           block([-.033,.012,0],[.072,.065,.009],MILK,degrees(12,11,29)),
           block([.019,-.011,-.006],[.067,.095,.008],CREAM,degrees(14,-28,-24))]
    paper=s.prop('Tissue',sheet,tissue,r)
    touch=wave(u,.009,.16)
    s.hand(1,s.mix([.236,1.022,.219],paper.point([.022,0,.029]),touch),
           EY,-EX,form='fruit',r=.029,close=.16+.437*touch+.19*cover,
           pole=V(.947,-.483,-.175),solver='offset',name='Hold tissue')
    s.a.targets[-1].touch=touch
    s.palm(-1,boxpos+[-.091,.054,-.015],EZ,-EY,name='Steady box')
    s.mark(Take_tissue=.164,Cover_nose=.448,Inhale=.489,Sneeze=.611,Recover=.812)


def _desk(s,o,h=.686):
    s.table(h,o[2]+.512,.98,.504)
    return o+h*EY


def _sew(s,o):
    u=s.u
    first=hold(u,.107,.357,.409,.567)
    second=hold(u,.584,.794,.864,.991)
    pull=first+.83*second
    step=wave(u,.379,.536)
    dip=pulse(u,.12,.054)+pulse(u,.566,.047)
    s.body(lean=12-8*pull+3*dip,twist=-8+18*pull,roll=4-8*pull)
    r=degrees(62-15*pull,4+7*pull,-8+14*step)
    c=o+V(-.048-.026*pull,.766+.029*pull,.39-.024*pull)
    ring=[disk([0,0,0],EZ,.118,.008,CREAM),loop([0,0,0],EZ,.132,.015,.021,OAK),
          loop([0,0,0],EZ,.134,.004,.015,BARK),box([0,.136,0],[.038,.016,.018],GOLD),
          rod([-.026,.142,0],[.026,.142,0],.003,IRON),
          rod([-.035,-.086,-.006],[.003,.031,-.006],.004,PINE)]
    for j in range(5):
        a=TAU*j/5
        ring.append(disk([.002+.029*sin(a),.035+.029*cos(a),-.006],EZ,.018,.004,CLAY))
    ring.append(disk([.002,.035,-.008],EZ,.019,.006,GOLD))
    hoop=s.prop('Embroidery hoop',ring,c,r)
    s.hand(-1,hoop.point([-.118,-.034,0]),hoop.direction(EY),EX,form='fruit',r=.027,
           pole=V(-.838,-.738,-.39),close=.748,name='Hold hoop')
    hole=hoop.point(V(.022+.026*step,-.044+.023*step,-.005))
    arc=V(.333*pull,.179*pull,.014*pull)
    advance=hold(u,.012,.108,.139,.223)+hold(u,.446,.551,.592,.673)
    tip=hole+arc+mv(r,V(0,0,-.055+.064*advance))
    axis=unit(V(.243+.356*pull,.859,-.442+.267*pull))
    needle=s.prop('Needle',[rod([0,0,0],[0,.086,0],.003,STEEL),
                   loop([0,.085,0],EZ,.004,.0015,.003,INK,n=10)],tip,along(axis))
    eye=needle.point([0,.086,0])
    s.hand(1,needle.point([.011,.053,-.003]),EY,-EX,form='fruit',r=.026,close=.758+.103*dip,
           pole=V(.794,-.777,-.429),name='Pinch needle')
    middle=(hole+eye)*.5-V(.009,.016*(1.-pull),.009)
    s.rope('Thread at stitch',hole,middle,.0027,PLUM)
    s.rope('Thread at needle',middle,eye,.0027,PLUM)
    for j,t in enumerate((.151,.608)):
        x=.022+.026*j;y=-.044+.023*j
        s.prop('Stitch '+str(j),[rod([x-.021,y-.007,-.006],[x,y,-.006],.003,PLUM)],c,r,show=t*s.d)
    s.eyes(s.mix(hole,eye,.32*pull),.792,.091)
    s.mark(First_stitch=.121,Draw_thread=.341,Turn_hoop=.487,Next_stitch=.564,Pull_taut=.803)


def _blocks(s,o):
    u=s.u
    base=_desk(s,o,.669)
    arch=base+V(0,0,.414)
    for k in PAIR:
        for i in range(2):
            s.static([box(arch+[.078*k,.036+.072*i,0],[.068,.072,.087],(JADE,GOLD)[(i+(k>0))%2]),
                      box(arch+[.078*k,.036+.072*i,.044],[.024,.024,.004],MILK)])
    a=wave(u,.162,.392)
    b=wave(u,.593,.817)
    rest=wave(u,.85,.986)
    lean=hold(u,.038,.143,.384,.486)+hold(u,.465,.573,.809,.934)
    s.body(lean=9+11*lean-9*rest,twist=-16+16*a+19*wave(u,.408,.565)-19*b,
           roll=5-6*a-4*wave(u,.422,.56)+7*b)
    beam=[box([0,0,0],[.258,.056,.095],BLUE),
          box([0,.0,.048],[.214,.012,.004],CREAM)]
    roof=[box([0,.01,0],[.246,.02,.091],CLAY)]
    for k in PAIR:
        roof.append(block([.059*k,.057,0],[.161,.021,.094],RED,degrees(0,0,-k*35)))
        roof.append(block([.04*k,.044,0],[.121,.014,.062],OAK,degrees(0,0,-k*35)))
    roof+=[disk([0,.046,0],EZ,.032,.083,GOLD),disk([0,.046,.043],EZ,.023,.005,CREAM)]
    beam_c=base+V(-.262+.262*a,.028+.144*a+.167*sin(PI*a),.371+.043*a)
    roof_c=base+V(.244-.244*b,.2*b+.161*sin(PI*b),.363+.051*b)
    pieces=[s.prop('Lintel',beam,beam_c,degrees(0,-11*(1-a),4*sin(PI*a))),
            s.prop('Roof',roof,roof_c,degrees(0,12*(1-b),-6*sin(PI*b)))]
    for k,piece,when,loc in [(-1,pieces[0],(.012,.137,.411,.547),[-.061,.043,-.011]),
                             (1,pieces[1],(.421,.572,.836,.977),[.028,.082,-.008])]:
        arrive=hold(u,*when)
        wait=base+V(k*.131,.049,.274)
        grip=piece.point(loc)
        path=s.mix(wait,grip,arrive)+V(k*.021*sin(PI*arrive),.103*sin(PI*arrive),-.031*sin(PI*arrive))
        s.hand(k,path,EY,-k*EX,form='fruit',r=.037,close=.154+.668*arrive,
               pole=V(k*.852,-.754,-.347),name='Set block')
        s.a.targets[-1].touch=arrive
    s.eyes(s.mix(beam_c,roof_c,wave(u,.36,.499)),.845,.114)
    s.mark(Pick_lintel=.141,Bridge=.393,Pick_roof=.575,Set_roof=.821,Admire=.953)


def _chess(s,o):
    u=s.u
    base=_desk(s,o,.679)
    board=base+V(0,.019,.483)
    s.static([box(board-[0,.011,0],[.416,.016,.416],BARK)])
    for i in range(8):
        for j in range(8):
            s.static([box(board+[(i-3.5)*.048,-.002,(j-3.5)*.048],[.048,.004,.048],
                          CREAM if (i+j)%2 else MOSS)])
    for i,j,kind,tone in [(1,0,1,MILK),(0,1,0,MILK),(2,2,0,MILK),(6,2,0,MILK),
                          (6,6,1,INK),(4,5,0,INK),(2,4,0,INK),(1,5,0,INK),(5,7,2,INK)]:
        q=board+[(i-3.5)*.048,0,(j-3.5)*.048]
        height=(.033,.063,.051)[kind]
        s.static([disk(q+.005*EY,EY,.018,.01,tone),
                  rod(q,q+height*EY,.009,tone),
                  bead(q+height*EY,.014,tone,.914)])
        if kind==1:
            s.static([rod(q+height*EY,q+(height+.025)*EY,.003,GOLD),
                      rod(q+[-.01,height+.019,0],q+[.01,height+.019,0],.003,GOLD)])
    move=wave(u,.391,.597)
    tap=pulse(u,.809,.032)
    think=1.-wave(u,.165,.38)
    reach=hold(u,.163,.318,.838,.99)
    s.body(lean=16+5*think+7*reach,twist=-7+11*wave(u,.177,.363)-12*move+24*wave(u,.6,.775)-11*wave(u,.826,.978),
           roll=6*think-7*wave(u,.607,.785)+5*wave(u,.811,.975))
    start=board+[.072,0,-.12]
    landing=board+[-.024,0,-.072]
    pl=s.mix(start,landing,move)+V(.025*sin(PI*move),.124*sin(PI*move),0)
    horse=s.prop('Ivory knight',[disk([0,.005,0],EY,.018,.01,MILK),
              rod([0,.009,0],[0,.051,-.004],.011,MILK),
              block([0,.048,.004],[.021,.025,.036],MILK,degrees(19)),
              bead([.011,.054,.008],.003,INK)],
              pl,degrees(0,-31*move))
    clock=base+V(.306,.047,.422)
    s.static([box(clock,[.155,.094,.083],OAK)])
    for k in PAIR:
        hub=clock+[.037*k,0,-.043]
        s.static([disk(hub,EZ,.032,.006,CREAM),rod(hub-.004*EZ,hub+[k*.011,.019,-.004],.002,INK)])
    key=clock+V(-.036,.066-.013*tap,-.003)
    s.prop('Clock key',[disk([0,0,0],EY,.022,.028,JADE)],key)
    s.prop('Other key',[disk([0,0,0],EY,.022,.028,PLUM)],clock+V(.036,.053+.013*wave(u,.798,.832),0))
    take=hold(u,.192,.347,.623,.762)
    press=hold(u,.624,.776,.839,.976)
    rest=base+V(.172,.052,.307)
    p=s.mix(rest,horse.point([0,.051,0]),take)
    p=s.mix(p,key+V(0,.061-.029*tap,-.019),press)
    p+=V(0,.077*sin(PI*take)+.062*sin(PI*press),0)
    s.hand(1,p,EY,-EX,form='fruit',r=.026,close=.333+.547*take+.313*press,pole=V(.931,-.096,-.39),name='Knight and clock')
    s.a.targets[-1].touch=np.maximum(take,tap)
    gaze=s.mix(s.mix(landing,start,wave(u,.085,.227)),pl,wave(u,.348,.55))
    gaze=s.mix(gaze,clock,hold(u,.581,.744,.809,.926))
    s.eyes(gaze,.767,.112)
    cheek=_face(s,[-.094,.004,.074])
    s.hand(-1,s.mix(base+[-.245,.036,.294],cheek,think),EY,EX,form='fruit',r=.029,
           close=.512+.132*think,pole=V(-.653,-.907,-.108),name='Think')
    s.a.targets[-1].touch=think
    s.mark(Consider=.129,Grip_knight=.357,Move=.484,Place=.602,Press_clock=.809,Wait=.952)


def _flower(s):
    u=s.u
    s.table(.817,.507,.888,.501)
    turn=wave(u,.153,.409)
    straighten=wave(u,.522,.753)
    examine=wave(u,.733,.978)
    reach=hold(u,.047,.142,.79,.956)
    s.body(.056+.027*turn-.048*examine,-.043+.075*turn,.026,16+6*turn-15*examine,
           -12+21*turn-16*straighten,4*turn-11*examine)
    pot=V(-.015,.817,.419)
    spin=degrees(0,59-61*turn)
    parts=[disk([0,.009,0],EY,.127,.018,PINE),
           turn_part([0,0,0],[[.018,.078],[.153,.106],[.173,.115],[.181,.116],[.181,0]],CLAY),
           disk([0,.183,0],EY,.103,.009,BARK),
           loop([0,.138,0],EY,.108,.009,.013,CREAM),
           rod([.018,.172,.014],[.018,.498,.014],.006,OAK),
           rod([.009,.369,-.016],[.009,.369,.027],.005,GOLD),
           rod([.009,.369,.027],[.046,.369,.027],.005,GOLD),
           rod([.009,.369,-.016],[.046,.369,-.016],.005,GOLD)]
    for i in range(6):
        a=i*TAU/6
        parts.append(bead([.072*cos(a),.23+.023*cos(3*a),.072*sin(a)],.034,
                          MOSS if i%2 else LEAF,2.6,14,degrees(0,-a,-57)))
    planter=s.prop('Planter',parts,pot,spin)
    pivot=planter.point([0,.188,0])
    adjust=-31+27*straighten+2.6*sin(TAU*(u-.752)*6)*pulse(u,.811,.091)
    rot=spin@degrees(0,0,adjust)
    petals=[rod([0,0,0],[0,.308,0],.007,PINE),
            bead([0,.321,0],.034,GOLD,.82)]
    for j in range(7):
        a=j*TAU/7
        petals.append(bead([.045*sin(a),.321+.045*cos(a),0],.021,PEACH,1.68,16,degrees(0,0,-a/RAD)))
    bloom=s.prop('Bloom',petals,pivot,rot)
    left=hold(u,.008,.13,.782,.96)
    right=hold(u,.29,.489,.8,.974)
    grip=planter.point([-.073,.147,-.079])
    s.hand(-1,s.mix([-.245,1.082,.195],grip,left),EY,EX,form='fruit',close=.25+.436*left,
           name='Turn pot')
    s.a.targets[-1].touch=left
    stem=bloom.point([.014,.191,-.01])
    s.hand(1,s.mix([.267,1.031,.197],stem,right)+V(.062*sin(PI*right),0,0),
           bloom.direction(EY),-EX,form='fruit',close=.19+.503*right,name='Guide stalk')
    s.a.targets[-1].touch=right
    s.eyes(s.mix(grip,bloom.point([0,.312,0]),wave(u,.147,.399)),.821,.12)
    s.mark(Grip_rim=.131,Turn=.284,Hold_stem=.491,Guide_to_stake=.734,Check=.927)


def _stretch(s):
    u=s.u
    up=hold(u,.103,.437,.669,.962)
    inhale=hold(u,.022,.318,.613,.846)
    bend=hold(u,.408,.561,.612,.747)
    sag=pulse(u,.071,.061)+.68*pulse(u,.927,.064)
    s.body(.033-.025*up+.031*sag,.038*bend-.015*sin(TAU*u),.013+.018*inhale,
           8-17*inhale+5*sag,-4+8*up,2+13*bend)
    s.static([disk([0,.001,-.036],EY,.523,.002,ICE,48),
              loop([0,.002,-.036],EY,.492,.019,.002,JADE,n=48),
              loop([0,.002,-.036],EY,.449,.006,.002,GOLD,n=48)])
    s.eyes(V(-.308*bend,.966+1.061*inhale,.924),.671,.081)
    for k,j in [(-1,7),(1,33)]:
        phase=s.u+k*.012*sin(PI*u*2)
        sweep=draw_curve(phase,(.052,-1.354),(.141,-1.189),(.286,.042),(.458,1.441),
                         (.614,1.475),(.711,1.247),(.837,.031),(.958,-1.213),(1,-1.263))
        radius=.419+.057*up-.023*sag+.009*k*bend
        location=V(k*radius*cos(sweep),radius*sin(sweep),.121+.061*sin(PI*up)+.033*inhale)
        end=s.a.at(j)+mv(s.a.r[3],location)
        s.hand(k,end,EY,-k*EX,form='fruit',close=.26-.19*up+.12*sag,
               pole=V(k*.66,-.639+.571*up,-.919),name='Stretch')
        # Free arms have no object attachment.
        s.a.targets[-1].touch=s.zeros.copy()
    s.mark(Exhale=.071,Sweep_out=.29,Reach_high=.452,Side_bend=.583,Release=.78,Relax=.964)


def _snooze(s,o):
    u=s.u
    drowse=1.-wave(u,.207,.339)
    snap=pulse(u,.313,.063)
    reach=hold(u,.303,.571,.676,.889)
    tap=pulse(u,.615,.041)
    relax=wave(u,.705,.962)
    s.body(lean=-3+23*drowse-11*snap+17*reach-12*relax,
           twist=-7*drowse+26*reach-6*relax,roll=8*drowse-24*reach+3*relax)
    s.a.r[5]=s.a.r[5]@degrees(12*drowse-7*snap,0,7*drowse)
    table=o+V(.681,.607,.195)
    s.static([disk(table-[0,.019,0],EY,.149,.038,OAK),rod(table-.582*EY,table-.033*EY,.034,PINE),
              disk(table-.592*EY,EY,.126,.03,BARK)])
    c=table+[-.042,.115,.003]
    alarm=hold(u,.165,.225,.601,.647)
    w=alarm*sin(TAU*u*31.)
    housing=[disk([0,0,0],EZ,.094,.083,JADE),disk([0,0,.045],EZ,.082,.013,CREAM),
             loop([0,0,.054],EZ,.083,.007,.011,GOLD),
             rod([0,0,.055],[.031,-.015,.055],.005,INK),
             rod([0,0,.055],[0,.066,.055],.004,INK)]
    for a in range(12):
        housing.append(rod([.066*sin(a*PI/6),.066*cos(a*PI/6),.054],
                           [.074*sin(a*PI/6),.074*cos(a*PI/6),.054],.002,INK,6))
    for k in PAIR:
        housing.extend([rod([k*.037,-.069,0],[k*.056,-.111,0],.009,IRON),
                        bead([k*.057,.091,0],.039,GOLD,.69,18,degrees(0,0,-31*k))])
    r=degrees(0,-17,1.53*w)
    clock=s.prop('Alarm clock',housing,c,r)
    button=clock.point(V(.0,.126-.014*tap,0))
    s.prop('Snooze button',[rod([0,-.038,0],[0,0,0],.008,STEEL),
           disk([0,.001,0],EY,.022,.013,RED)],button,r)
    s.prop('Alarm hammer',[rod([0,0,0],[0,.049,0],.004,IRON),bead([0,.05,0],.009,IRON)],
           clock.point([0,.074,-.019]),r@degrees(0,0,25*w))
    s.eyes(s.mix(o+[-.19,.421,.639],c,hold(u,.221,.365,.7,.939)),.843,.127)
    raise_arm=hold(u,.267,.552,.702,.918)
    rest=o+V(.197,.564,.333)
    swing=sin(PI*raise_arm)
    p=s.mix(rest,button+V(-.008,.056-.051*tap,0),raise_arm)+V(0,.137*swing,.079*swing)
    s.palm(1,p,s.mix(EZ,unit(EX+.36*EZ),raise_arm),-EY,pole=V(.719,-.864,-.743),name='Stop alarm')
    s.a.targets[-1].touch=(tap>.89).astype(float)
    s.palm(-1,o+V(-.168+.036*reach,.556,.323+.037*reach),name='Brace thigh')
    s.mark(Nod_off=.116,Alarm=.186,Startle=.315,Reach=.505,Silence=.615,Recline=.89)


def _game(s,o):
    u=s.u
    bank=s.C((0,0),(.113,-.09),(.28,.86),(.362,1),(.471,.286),(.57,-.92),(.696,-.59),(.79,.03),(.938,0))
    burst=pulse(u,.784,.069)
    ease=wave(u,.81,.977)
    dodge=pulse(u,.526,.088)
    press=pulse(u,.318,.041)+pulse(u,.627,.047)+burst
    effort=np.sqrt(bank*bank+.016)-.126
    s.body(lean=6+8*effort+12*dodge-11*burst-12*ease,twist=-12*bank+4*dodge,
           roll=14*bank-4*dodge)
    s.eyes(o+V(-.569*bank,1.103-.216*dodge+.18*burst,1.944),.842,.111)
    c=o+V(-.13*bank,.735+.058*effort+.113*burst-.083*ease,
           .319+.063*dodge+.067*burst-.058*ease)
    r=degrees(9+6*dodge-11*burst,-13*bank,26*bank-6*dodge)
    parts=[box([0,0,.021],[.174,.038,.079],INK),
           box([0,.023,.036],[.057,.008,.028],STEEL),
           box([-.061,.027,.042],[.034,.009,.011],CREAM),
           box([-.061,.027,.042],[.011,.009,.034],CREAM)]
    for k in PAIR:
        parts.extend([bead([k*.076,0,.011],.049,INK,.587),
                      rod([k*.078,0,.018],[k*.103,-.019,-.065],.024,PINE),
                      disk([k*.037,.031,.001],EY,.014,.026,IRON),
                      disk([k*.037,.045,.001],EY,.016,.008,JADE)])
    for i,tone in enumerate((GOLD,RED,JADE,GLASS)):
        parts.append(disk([.069+.013*cos(i*PI*.5),.026,.032+.013*sin(i*PI*.5)],EY,.0065,.008,tone))
    pad=s.prop('Controller',parts,c,r)
    for k in PAIR:
        hit=pad.point([k*.09,-.008,-.018])
        keys=press if k==1 else .56+.32*bank
        s.hand(k,hit,pad.direction(EY),pad.direction(-k*EX),form='fruit',r=.034,
               close=.697+.201*keys,pole=V(k*.655,-.89,-.704),name='Controller grip')
    s.mark(Steer=.23,Hold_turn=.36,Dodge=.539,Countersteer=.631,Boost=.784,Settle=.94)


def _scope(s):
    u=s.u
    lift=hold(u,.045,.277,.749,.973)
    scan=hold(u,.332,.515,.576,.763)
    twist=s.C((0,0),(.286,0),(.443,.89),(.514,.79),(.651,1.28),(.74,1.23),(1,1.23))
    s.body(.039-.023*lift,.044*scan-.019,.014,12-17*lift+3*scan,-8+13*lift+13*scan,5-9*scan)
    s.eyes(V(.071+.638*scan,1.153+.597*lift-.209*scan,.793+.782*lift),.769,.09)
    r=blend(degrees(17,6,-11),s.a.r[5],lift)
    c=s.mix([.014,1.067,.143],_face(s,[.036,.017,.095]),lift)
    body=[disk([0,0,.118],EZ,.036,.198,BLUE),disk([0,0,.017],EZ,.033,.034,INK),
          disk([0,0,.128],EZ,.038,.012,GOLD),disk([0,0,.042],EZ,.039,.009,CREAM)]
    for j in range(7):
        a=j*TAU/7
        body.append(rod([.036*sin(a),.036*cos(a),.058],[.036*sin(a),.036*cos(a),.11],.003,SKY))
    barrel=s.prop('Kaleidoscope',body,c,r)
    front=[disk([0,0,0],EZ,.045,.069,PINE),loop([0,0,.035],EZ,.046,.006,.009,GOLD),
           disk([0,0,.036],EZ,.038,.008,CREAM),disk([0,0,.04],EZ,.009,.005,GOLD)]
    for j in range(8):
        phi=j*TAU/8
        front.extend([disk([.025*sin(phi),.025*cos(phi),.041],EZ,.009,.004,(RED,JADE,SKY,GOLD)[j%4],10),
                      rod([.044*sin(phi),.044*cos(phi),-.028],[.044*sin(phi),.044*cos(phi),.029],.003,SAND,6)])
    ring=s.prop('Pattern ring',front,barrel.point([0,0,.247]),r@xyz(z=twist))
    s.hand(1,barrel.point([.012,0,.081]),barrel.direction(EY),barrel.direction(-EX),
           form='fruit',r=.034,close=.825,pole=V(.913,-.573,-.148),name='Eye piece')
    s.hand(-1,ring.point([-.009,.001,0]),ring.direction(EZ),ring.direction(EX),
           form='vessel',r=.042,close=.804-.165*pulse(u,.48,.047),
           pole=V(-.917,-.684,-.247),name='Turn ring')
    s.mark(Raise=.157,Look=.292,Turn_ring=.404,Scan=.523,Turn_again=.623,Lower=.912)


def _chime(s):
    u=s.u
    lift=wave(u,.047,.357)
    seat=wave(u,.353,.443)
    attend=hold(u,.471,.625,.822,.979)
    s.body(.042-.03*lift+.019*attend,.032*sin(TAU*u),.016,9-14*lift+13*attend,
           5-8*lift-5*attend,3*lift-8*attend)
    peg=V(.046,1.577,.347)
    s.static([rod([-.418,0,.442],[-.418,1.701,.442],.023,BARK),
              disk([-.418,.023,.442],EY,.121,.046,OAK),
              rod([-.45,1.671,.442],[.321,1.671,.442],.023,OAK),
              rod([-.418,1.391,.442],[-.161,1.671,.442],.014,BARK),
              rod([.046,1.671,.442],[.046,1.577,.442],.008,GOLD),
              rod([.046,1.577,.445],[.046,1.577,.296],.008,GOLD),
              rod([.046,1.577,.298],[.046,1.604,.298],.008,GOLD)])
    ring=peg+V(-.021*(1-lift),-.421+.464*lift-.071*seat,-.11+.109*wave(u,.29,.395))
    s.prop('Hanging loop',[loop([0,0,0],EZ,.041,.006,.009,GOLD)],ring)
    pivot=ring-.036*EY
    elapsed=np.maximum(0,s.t-.625*s.d)
    swing=np.exp(-1.34*elapsed)*cos(np.sqrt(9.81/.203)*elapsed)
    start=wave(u,.529,.625)
    wag=-7*sin(PI*lift)+4*sin(PI*seat)+start*9*swing
    bell_r=degrees(5*sin(PI*lift),0,wag)
    shell=[rod([0,0,0],[0,-.067,0],.004,BARK),bead([0,-.064,0],.015,GOLD),
           turn_part([0,-.102,0],[[-.065,.071],[-.059,.077],[-.047,.066],[-.014,.057],
                  [.021,.048],[.036,.021],[.038,0]],JADE),
           loop([0,-.16,0],EY,.079,.008,.012,GOLD)]
    for i in range(6):
        a=i*TAU/6
        shell.append(bead([.058*sin(a),-.124,.058*cos(a)],.009,CREAM,1.47,10))
    bell=s.prop('Wind bell',shell,pivot,bell_r)
    phi=np.sqrt(9.81/.139)*elapsed
    tail_r=bell_r@degrees(0,18*sin(PI*lift)+21*start*np.exp(-.82*elapsed)*sin(phi),
                          21*start*np.exp(-1.05*elapsed)*cos(phi))
    tag=s.prop('Paper strip',[bead([0,0,0],.014,GOLD),
          rod([0,0,0],[0,-.047,0],.003,BARK),
          box([0,-.113,0],[.046,.139,.005],CREAM),
          box([0,-.163,0],[.047,.016,.006],RED),
          box([0,-.087,.003],[.014,.044,.003],PINE)],bell.point([0,-.163,0]),tail_r)
    release=wave(u,.456,.686)
    s.hand(1,s.mix(ring+[.033,.0,-.004],V(.227,.964,.182),release)+V(.127*sin(PI*release),0,-.083*sin(PI*release)),
           EY,-EX,form='fruit',r=.026,close=.696-.532*release,pole=V(.944,-.415,-.415),name='Hang ring')
    s.a.targets[-1].touch=1.-release
    nudge=wave(u,.466,.584)
    away=wave(u,.626,.799)
    guide=s.mix(bell.point([-.061,-.126,-.018]),tag.point([-.028,-.11,-.009]),nudge)
    left=s.mix(guide,[-.229,.917,.151],away)+V(-.094*sin(PI*away),0,-.057*sin(PI*away))
    s.hand(-1,left,EY,EX,form='fruit',r=.029,close=.381-.166*nudge,
           pole=V(-.864,-.738,-.483),name='Steady bell and flick paper')
    s.a.targets[-1].touch=(1.-away)*np.maximum(1.-nudge,nudge)
    s.eyes(s.mix(ring,tag.point([0,-.071,0]),wave(u,.389,.576)),.826,.121)
    s.mark(Raise=.254,Hook=.427,Let_go=.496,Flick_paper=.621,Watch_swing=.784)


def _top(s,o):
    u=s.u
    base=_desk(s,o,.683)
    s.static([disk(base+[0,.004,.485],EY,.205,.008,CREAM),
              loop(base+[0,.009,.485],EY,.193,.009,.002,JADE,n=46)])
    ready=hold(u,.015,.147,.299,.532)
    watch=wave(u,.405,.659)
    wobble=wave(u,.679,.992)
    s.body(lean=10+13*ready+16*watch-4*wobble,twist=8-11*ready-15*watch+17*wobble,roll=-3+10*watch-15*wobble)
    # Integrate angular velocity for a continuous transition out of the held twist.
    elapsed=np.maximum(.0,s.t-.295*s.d)
    spin=TAU*2.76*wave(u,.262,.329)*(1.-.679*wave(u,.43,.995))
    angle=-.85*wave(u,.153,.266)+np.cumsum(spin)/HZ
    precession=TAU*(.659*elapsed+.122*elapsed**2)
    tilt=(3+15*wobble)*wave(u,.335,.461)
    rot=ry(precession)@degrees(0,0,tilt)@ry(angle-precession)
    drift=wave(u,.298,.474)
    p=base+V(.069-.136*wave(u,.324,.597)+.11*wobble+.019*drift*sin(precession),
             .009,.416+.069*drift+.017*drift*cos(precession))
    shapes=[turn_part([0,0,0],[[0,0],[.002,.004],[.019,.015],[.035,.049],
            [.046,.052],[.061,.042],[.067,.019],[.068,0]],OAK,ID,24),
            rod([0,.047,0],[0,.13,0],.01,BARK),
            loop([0,.042,0],EY,.053,.008,.013,JADE),disk([0,.128,0],EY,.014,.008,GOLD)]
    for i in range(3):
        a=i*TAU/3
        shapes.append(bead([.028*sin(a),.063,.028*cos(a)],.01,(RED,BLUE,CREAM)[i],.43,12))
    top=s.prop('Spinning top',shapes,p,rot)
    grip=hold(u,.01,.155,.294,.482)
    twist=-.824*wave(u,.151,.265)+1.043*wave(u,.259,.343)
    hand=s.mix(base+[.206,.063,.303],top.point([0,.103,0]),grip)
    hand+=V(.031*sin(PI*grip),.096*sin(PI*grip),-.017*sin(PI*grip))
    s.hand(1,hand,EY,mv(ry(twist),-EX),form='fruit',r=.026,
           close=.169+.649*grip,pole=V(.93,-.295,-.432),name='Spin stem')
    s.a.targets[-1].touch=grip
    s.palm(-1,base+[-.236,.006,.34],EZ,-EY,pole=V(-.855,-.315,-.638),name='Brace table')
    s.eyes(p+.058*EY,.87,.079)
    s.mark(Grip=.157,Wind_up=.252,Release=.302,Follow=.564,Wobble=.908)


_SOFA={
    'Headset':(5.78,_headset),
    'FluffPillow':(4.39,_fluff),
    'Channel':(4.75,_channel),
    'CushionHug':(5.25,_hug),
    'Snooze':(6.38,_snooze),
    'Gamepad':(5.68,_game),
}

_STOOL={
    'SewingHoop':(6.64,_sew),
    'BuildArch':(6.86,_blocks),
    'KnightMove':(6.32,_chess),
    'SpinTop':(6.04,_top),
}

_STAND={
    'Curtains':(4.85,_curtains,.273,-.11),
    'Balloon':(5.48,_balloon,.259,-.09),
    'CoolDown':(5.98,_fan,.271,-.113),
    'Sneeze':(4.68,_sneeze,.26,-.127),
    'NurtureBloom':(5.85,_flower,.287,-.118),
    'WakeStretch':(6.86,_stretch,.269,-.085),
    'Kaleidoscope':(5.86,_scope,.269,-.112),
    'WindChime':(6.48,_chime,.267,-.093),
}


def home(action,seed,tempo):
    if action in _SOFA:
        seconds,build=_SOFA[action]
        s,o=_sofa(seconds/tempo,seed)
        build(s,o)
    elif action in _STOOL:
        seconds,build=_STOOL[action]
        s=Shot(seconds/tempo,seed,seat=True,env=dict(blocks=[],objects=[]))
        build(s,_seat(s))
    elif action in _STAND:
        seconds,build,width,stagger=_STAND[action]
        s=Shot(seconds/tempo,seed,width,stagger)
        build(s)
    else:
        raise ValueError("Unknown home action "+str(action))
    return s.done()


MOVES={"home":home}
