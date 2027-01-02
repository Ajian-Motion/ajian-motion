"""Small trades. Every worker, prop and event is generated on the current clock."""
from art_support import *

CORAL=[.88,.176,.234]
MINT=[.481,.808,.652]
APRICOT=[.998,.508,.255]
PETAL=[.993,.591,.729]
TEA_BROWN=[.63,.311,.166]
COFFEE_BROWN=[.24,.141,.089]
BRASS=[.78,.462,.16]


def stall(s,h=.883):
    s.table(h,.477,1.157,.54)
    s.static([box([0,h-.077,.732],[1.078,.05,.02],JADE),
             box([0,h-.069,.745],[1.076,.009,.008],SUN)])
    return h


def _ticket(seed,tempo):
    s=Shot(4.91/tempo,seed,.26,-.085)
    h=stall(s,.837)
    u=s.u
    c=V(-.019,1.079,.36)
    present=wave(u,.634,.898)
    engage=hold(u,.087,.318,.538,.744)
    squeeze=hold(u,.33,.415,.46,.529)
    s.body(.028+.016*engage+.007*present,-.033+.041*engage,.014*present,
           7+6*engage+3*present,-9+15*engage-4*present,3-5*engage)
    s.static([box([-.327,h+.011,.459],[.31,.022,.221],PINE),
              box([-.327,h+.032,.459],[.226,.028,.121],MILK),
              box([-.394,h+.047,.459],[.04,.004,.115],PEACH),
              cylinder([.041,h+.012,.355],.086,.024,BARK),
              loop([.041,h+.031,.355],EY,.085,.006,.028,GOLD)])
    # A real opening in the right stub, initially filled with a paper disk.
    card=[box([-.029,0,0],[.168,.005,.124],CREAM),
          box([.097,0,0],[.034,.005,.124],CREAM),
          box([-.074,.003,0],[.032,.003,.123],JADE),
          box([-.074,-.003,0],[.032,.003,.123],JADE)]
    for k in PAIR:
        card+=[box([.0675,0,.03725*k],[.025,.005,.0495],CREAM),
               box([.038,.003*k,0],[.009,.002,.119],RED)]
        for i in range(3):
            card+=[box([-.017,.003*k,.021*(i-1)],[.051-.008*i,.002,.006],BARK)]
    card+=[loop([.0675,0,0],EY,.018,.006,.006,GOLD)]
    p=c+V(-.069*(1-engage)*(1-present)+.012*present,.032*(1-engage)+.08*present,.082*present)
    rot=degrees(8*(1-engage)+57*present,-8+8*engage+12*present,3*(1-engage))
    ticket=s.prop('Admit one',card,p,rot)
    hole=ticket.point([.0675,0,0])
    s.hand(-1,ticket.point([-.104,.007,0]),form='fruit',r=.026,close=.56,name='Ticket edge')
    slot=s.mix([.231,1.041,.305],hole,engage)+V(0,.041*pulse(u,.174,.074),0)
    pin=slot+[.061,0,0]
    for k in PAIR:
        r=degrees(z=k*(14-10*squeeze))
        jaw=[rod([-.072,0,0],[.142,0,0],.008,STEEL),
             rod([.049,0,0],[.149,0,0],.014,JADE),
             box([-.061,0,0],[.034,.013,.034],IRON)]
        s.prop('Punch arm '+str(k),jaw,pin,r)
    s.prop('Hinge',[disk([0,0,0],EZ,.015,.031,GOLD)],pin)
    s.hand(1,pin+[.089,0,0],EX,-EY,r=.026,close=.59+.4*squeeze,
           mode='power',name='Spring punch')
    drop=np.maximum(0.,s.t-.428*s.d)
    punched=np.where((u<.428)[:,None],hole,c+[.0675,0,0]-V(.006*drop,np.minimum(4.905*drop**2,c[1]-h-.027),0))
    s.prop('Paper dot',[cylinder([0,0,0],.012,.005,CREAM)],punched,
           degrees(8*(1-engage)*(1-present)+sin(43*drop)*31*pulse(u,.453,.019)))
    s.eyes(s.mix(hole,[.064,1.46,1.832],wave(u,.691,.93)),.889)
    s.mark(Feed=.263,Close=.411,Punch=.428,Retract=.613,Return_ticket=.902)
    return s.done()


def _measure(seed,tempo):
    s=Shot(5.57/tempo,seed,.291,.122)
    u=s.u
    h=stall(s,.892)
    pull=s.C((0,0),(.12,0),(.395,.47),(.481,.49),(.735,1),(.821,.974),(.91,.999),(1,.999))
    side=s.C((0,-.78),(.138,-1),(.458,-.12),(.718,.889),(.855,.96),(1,.84))
    s.body(.048+.024*side**2,.056*side,.006,14+4*side**2,18*side,-6*side)
    o=V(-.308,h+.096,.397)
    cloth=V(-.308,h+.013,.397)
    s.static([box([.023,h+.009,.56],[.879,.018,.052],CREAM),
              *[box([-.307+.016*j,h+.02,.545+(.008 if j%5==0 else .003)],
                    [.003,.004,.033 if j%5==0 else .019],INK) for j in range(46)]])
    for sign in PAIR:
        s.static([box(o+[0,-.039,.166*sign],[.057,.116,.026],PINE),
                  disk(o+[0,0,.179*sign],EZ,.038,.042,GOLD)])
    length_out=.168+.48*pull
    s.prop('Fabric bolt',[disk([0,0,0],EZ,.085,.27,BLUE),
              disk([0,0,0],EZ,.028,.349,BARK),
              *[loop([0,0,j*.108],EZ,.087,.008,.018,SKY) for j in PAIR],
              box([0,.086,0],[.009,.004,.266],CREAM)],
              o,degrees(z=.48*pull/.085/RAD))
    sheet=[box([.5,0,0],[1,.007,.267],BLUE)]
    for k in PAIR:
        sheet+=[box([.5,.004,.109*k],[1,.002,.018],SKY),
                box([.5,.004,.088*k],[1,.002,.005],CREAM)]
    s.prop('Measured fabric',sheet,cloth)
    s.stage.scene['objects'][-1]['stretch']=V(length_out,1,1).tolist()
    end=cloth+V(length_out,0,0)
    s.prop('Leading hem',[box([0,.006,0],[.022,.014,.268],GOLD),
                         rod([0,.021,-.117],[0,.021,.117],.012,SAND)],end)
    s.hand(1,end+[.013,.032,-.018],EZ,-EY,r=.026,name='Pull selvedge',mode='power')
    # The left palm controls the roll during the first pull, then moves down to the cloth.
    release=wave(u,.386,.583)
    left=s.mix(o+[0,.088,-.013],cloth+[.147,.012,-.009],release)
    left+=V(0,.047*pulse(u,.454,.066),0)
    s.palm(-1,left,unit(V(.45,0,.89)), -EY,name='Hold fabric')
    s.eyes(s.mix(end,end+[0,.011,.158],wave(u,.575,.769)),.89)
    s.mark(Pinch=.115,Draw=.295,Flatten=.547,Measure=.743,Align=.917)
    return s.done()


def _cut_pattern(seed,tempo):
    s=Shot(5.84/tempo,seed,.286,-.091)
    u=s.u
    h=stall(s,.921)
    opening=wave(u,.802,.948)
    close=hold(u,.112,.202,.236,.302)+hold(u,.345,.436,.466,.534)+hold(u,.583,.674,.715,.787)
    adv=s.C((0,0),(.102,0),(.206,.028),(.339,.106),(.436,.129),
            (.579,.195),(.698,.233),(.75,.235),(.971,.055),(1,.043))
    s.body(.042+.026*adv/.235,-.022+.045*adv/.235,.005-.02*adv/.235,
           11+10*adv/.235,2+7*adv/.235,-1-3*adv/.235)
    # Two touching panels lie flat until the shears have reached the far edge.
    c=V(.033,h+.006,.418)
    for k in PAIR:
        panel=[box([k*.136,0,0],[.272,.007,.328],MINT),
              box([k*.017,.004,0],[.003,.001,.326],PINE)]
        for j in range(-3,4):
            panel.append(box([k*.137,.004,.047*j],[.269,.002,.008],CREAM))
        for j in range(5):
            panel.append(box([k*(.04+.047*j),.005,0],[.008,.002,.326],JADE))
        s.prop('Cut panel '+str(k),panel,c+V(-.106*opening if k<0 else 0,0,0))
    p=V(.033+.122*opening,h+.016+.086*opening,.27+adv)
    hinge=degrees(y=34*opening)
    for k in PAIR:
        q=hinge@degrees(x=k*(11-10.2*close))
        s.prop('Shears '+str(k),[plank([.003*k,0,-.082],[.003*k,0,.113],.006,.015,STEEL),
             loop([.003*k,0,-.092],EX,.029,.009,.018,PLUM),
             rod([.003*k,0,-.064],[.003*k,0,-.028],.008,PLUM)],p,q)
    s.prop('Scissor pin',[disk([0,0,0],EX,.014,.023,GOLD)],p,hinge)
    s.hand(1,p+mv(hinge,[.027,.026,-.074]),EY,-EX,r=.032,form='fruit',
            close=.43+.5*close,name='Shears')
    left=c+V(-.116-.106*opening,.009,-.062+.094*wave(u,.246,.554))
    s.palm(-1,left,EZ,-EY,name='Guide fabric')
    s.eyes(p+mv(hinge,[0,0,.083]),.927)
    s.mark(First_cut=.202,Second_cut=.436,Finish_cut=.674,Separate=.892,Inspect=.969)
    return s.done()


def _register(seed,tempo):
    s=Shot(5.69/tempo,seed,.29,-.123)
    u=s.u
    h=stall(s,.849)
    o=V(.013,h,.438)
    crank=hold(u,.227,.499,.541,.72)
    pop=wave(u,.416,.506)
    draw=hold(u,.454,.587,.824,.976)
    send=wave(u,.667,.85)
    s.body(.031+.044*crank+.051*send,.047*crank-.056*send,.009,
           9+7*crank+10*send,12*crank-19*send,-4*crank+4*send)
    s.stage.put([box([0,.053,.027],[.376,.106,.239],PINE),
               box([0,.138,0],[.367,.075,.304],JADE),
               box([0,.22,.057],[.349,.125,.179],PINE),
               box([0,.22,.148],[.311,.085,.012],GOLD),
               box([0,.286,.062],[.326,.017,.143],GOLD),
               disk([.181,.224,.044],EX,.06,.035,BARK),
               *[box([0,.206+j*.016,.155],[.231,.006,.007],BRASS) for j in range(3)]],o)
    for i,(x,start) in enumerate(((-.114,.101),(-.047,.205))):
        press=pulse(u,start,.033)
        s.prop('Amount key '+str(i),
             [cylinder([0,0,0],.011,.046,GOLD),cylinder([0,.019,0],.026,.016,CREAM)],
             o+V(x,.197-.018*press,-.098))
    s.stage.put([cylinder([x,.211,-.098],.025,.036,GOLD) for x in (.027,.097)],o)
    flags=[]
    for k in PAIR:
        flags+=[box([k*.057,0,0],[.096,.082,.014],CREAM),
                rod([k*.057,-.144,0],[k*.057,-.026,0],.009,BRASS)]
    flags+=[loop([-.057,0,.009],EZ,.03,.009,.004,PINE),
            box([.057,0,.009],[.012,.057,.004],PINE)]
    s.prop('Amount flags',flags,o+V(0,.217+.135*pop,.067))
    arm=s.prop('Register crank',[rod([0,0,0],[0,.13,0],.013,GOLD),
                  rod([0,.131,0],[.116,.131,0],.019,BARK)],
                o+[.204,.226,.044],degrees(-18-135*crank))
    s.hand(1,arm.point([.068,.131,0]),EX,-EY,mode='power',name='Crank')
    drawer=o+V(0,.051,-.086-.133*draw)
    s.prop('Change drawer',[box([0,0,0],[.329,.046,.149],BARK),
            box([0,.014,-.071],[.338,.077,.022],GOLD),
            *[box([.076*k,.03,0],[.009,.023,.129],SAND) for k in (-2,-1,0,1,2)],
            *[cylinder([x,.032,0],.025,.019,STEEL) for x in (.04,.116)]],drawer)
    dish=o+[-.319,0,-.101]
    s.stage.put([cylinder([0,.009,0],.079,.018,JADE),loop([0,.021,0],EY,.081,.007,.015,PINE)],dish)
    coin=s.mix(drawer+[-.108,.032,0],dish+[0,.024,0],send)
    coin+=V(0,.147*sin(PI*send),0)
    s.prop('Change',[cylinder([0,0,0],.027,.01,GOLD),loop([0,.006,0],EY,.021,.004,.003,SUN)],coin)
    p=o+s.C((0,-.167,.318,-.112),(.101,-.114,.228,-.098),
         (.155,-.082,.28,-.102),(.205,-.047,.228,-.098),
         (.31,-.115,.286,-.127),(.452,-.143,.251,-.139),(.565,-.138,.224,-.249))
    p=s.mix(p,coin+.026*EY,wave(u,.532,.659))
    p+=V(-.017,.087,.003)*wave(u,.854,.961)[:,None]
    s.hand(-1,p,form='fruit',r=.026,close=.39+.52*hold(u,.613,.681,.834,.907),name='Keys and change')
    s.eyes(s.mix(p,arm.point([0,.094,0]),hold(u,.184,.32,.423,.572)),.853)
    s.mark(Set_amount=.205,Turn_crank=.389,Show_total=.501,Open_drawer=.574,Take_change=.67,Pay=.85)
    return s.done()


def _key_shop(seed,tempo):
    s=Shot(6.56/tempo,seed,.287,-.116)
    u=s.u
    h=stall(s,.849)
    o=V(.01,h,.42)
    feed=wave(u,.235,.334)+wave(u,.446,.542)
    raise_key=wave(u,.74,.922)
    cut=hold(u,.082,.156,.179,.231)+hold(u,.33,.386,.409,.461)+hold(u,.554,.611,.653,.708)
    s.body(.041+.031*cut-.031*raise_key,-.022+.041*cut,.015*raise_key,14+5*cut-13*raise_key,
           4+5*cut-11*raise_key,-2*cut+3*raise_key)
    s.stage.put([box([0,.031,0],[.572,.062,.294],PINE),
            box([.124,.184,.107],[.127,.316,.077],JADE),
            box([0,.087,-.032],[.527,.058,.097],STEEL),
            disk([.134,.315,.047],EZ,.068,.064,GOLD)],o)
    car=o+V(.046*feed,.151,-.044)
    s.prop('Sliding vise',[box([-.047,-.013,0],[.326,.041,.086],JADE),
            box([-.061,.023,0],[.145,.052,.035],IRON),
            rod([-.24,.066,0],[-.163,0,0],.014,GOLD),
            rod([-.24,.066,0],[-.24,.146,0],.017,BARK)],car)
    key=car+V(.008*raise_key,.068+.209*raise_key,.031-.038*raise_key)
    rot=degrees(0,11*raise_key,7*raise_key)
    keyparts=[loop([-.151,0,0],EZ,.058,.024,.02,GOLD),
           box([-.009,-.006,0],[.225,.036,.018],GOLD),
           box([-.073,.021,0],[.074,.021,.018],GOLD),
           *[box([.095-.046*j,.021,0],[.02,.021,.018],GOLD) for j in range(4)]]
    blank=s.prop('Key blank',keyparts,key,rot)
    for j,t in enumerate((.154,.389,.618)):
        # The small brass tabs recede into the blank as the wheel passes.
        s.prop('Notch '+str(j),[box([0,0,0],[.027,.021,.018],GOLD)],
               blank.point(V(.072-.046*j,.021-.022*wave(u,t-.033,t),0)))
    g=o+V(.072,.343-.047*cut,-.013)
    wheel=[disk([0,0,0],EZ,.067,.013,STEEL),
           loop([0,0,0],EZ,.068,.008,.017,INK),disk([0,0,0],EZ,.023,.026,BRASS)]
    for a in np.arange(6)*TAU/6:
        wheel.append(disk([.043*cos(a),.043*sin(a),0],EZ,.012,.016,IRON))
    s.prop('Cutting wheel',wheel,g,degrees(z=1215*wave(u,.041,.738)))
    s.prop('Cutter slide',[rod([0,0,0],[0,0,.12],.02,STEEL),
            box([.043,.008,.098],[.16,.072,.062],PINE)],g)
    s.prop('Plunge handle',[rod([.037,0,.071],[.163,.018,-.074],.012,GOLD),
            rod([.163,-.035,-.074],[.163,.079,-.074],.019,BARK)],g)
    s.hand(1,g+[.163,.024,-.074],EY,-EX,name='Feed wheel')
    left=s.mix(car+[-.24,.107,0],blank.point([-.184,.006,0]),wave(u,.665,.741))
    left+=V(-.021*pulse(u,.697,.04),.042*pulse(u,.697,.041),0)
    s.hand(-1,left,form='fruit',r=.028,close=.67-.37*pulse(u,.703,.023),name='Vise and spare key')
    s.eyes(s.mix(g-.068*EY,key,wave(u,.664,.826)),.874)
    s.mark(First_notch=.154,Advance=.284,Second_notch=.389,Last_notch=.618,Release=.725,Inspect=.925)
    return s.done()


def _clean_window(seed,tempo):
    s=Shot(6.83/tempo,seed,.296,.11)
    u=s.u
    pane=.406
    for k in PAIR:
        s.static([box([k*.351,.875,pane],[.042,1.75,.046],PINE),
            box([k*.351,.043,pane],[.121,.086,.305],BARK)])
    s.static([box([0,1.694,pane],[.759,.046,.047],PINE),
              box([0,.894,pane],[.831,.061,.103],BARK),
              box([0,.832,pane],[.719,.075,.025],JADE)])
    # Each row disappears only when the working edge passes that height.
    keys=[(0,.262,1.215,pane-.138)]
    for i,x in enumerate((.203,0.,-.203)):
        start=.081+.295*i
        stop=start+.183
        keys+=[(start,x,1.602,pane-.011),(stop,x,.968,pane-.011),
               (stop+.03,x,1.076,pane-.06)]
    edge=s.C(*keys,(1,.149,1.095,pane-.157))
    for i,x in enumerate((.203,0.,-.203)):
        for j,y in enumerate((1.521,1.386,1.264,1.137,1.041)):
            rows=np.where((u>=.081+.295*i)&(edge[:,1]<y))[0]
            dots=[]
            for m in range(4):
                dx=(m-1.5)*.049+.009*sin(i+m+j*3)
                dy=.021*sin(m*3.2+j)
                dots+=[bead([dx,dy,0],.013+.006*(m%2),SKY,1.3,9),
                       bead([dx-.004,dy+.009,.008],.007,MILK,.72,7)]
            s.prop('Suds '+str(i)+' '+str(j),dots,[x,y,pane],hide=s.t[rows[0]])
    across=wave(u,.488,.731)
    low=(1.602-edge[:,1])/.634
    s.body(.009+.074*low,.011-.079*across,-.009,3+15*low,8-29*across,-4+8*across)
    blade=s.prop('Window blade',[box([0,0,0],[.24,.024,.016],INK),
            box([0,.019,0],[.239,.019,.029],GOLD),
            rod([0,0,0],[0,-.032,-.051],.011,STEEL),
            rod([0,.009,-.058],[0,-.13,-.058],.017,JADE)],edge)
    s.hand(1,blade.point([0,-.06,-.058]),EY,-EX,r=.026,name='Window blade',pole=V(.72,-.83,-.6))
    s.hand(-1,[-.351,1.17,pane-.023],EY,EX,name='Frame')
    s.eyes(edge,.816,.084)
    s.mark(Raise=.081,Right_pane=.263,Center_pane=.559,Last_strip=.854,Clear=.988)
    return s.done()


def _bouquet(seed,tempo):
    s=Shot(5.96/tempo,seed,.274,-.1)
    u=s.u
    h=stall(s,.85)
    lift=wave(u,.048,.263)
    tag=wave(u,.267,.566)
    display=wave(u,.696,.938)
    bow=pulse(u,.88,.092)
    s.body(.048-.029*lift+.025*bow,-.053+.054*lift,.014,
           12-7*lift+6*bow,-13+23*lift-11*tag+5*display,5-7*lift+2*display)
    c=V(-.168+.08*lift+.084*display,h+.119+.139*lift-.021*display,.347-.023*lift+.121*display)
    r=degrees(11*display,-11*lift+23*display,8*lift-9*display)
    flowers=[turn_part([0,0,0],[[-.104,.029],[-.08,.034],[.016,.047],[.124,.116],[.134,.115],
              [.128,.104],[.023,.04],[-.099,.026]],SAND),
              loop([0,.012,0],EY,.052,.011,.038,JADE)]
    for j in range(7):
        a=TAU*j/7
        p=V(.107*cos(a),.197+.023*cos(a*2),.101*sin(a))
        flowers+=[rod([.019*sin(a),-.112,.017*cos(a)],p,.006,PINE),
                 bead(p-[0,.042,0],.035,LEAF,1.82,11,degrees(0,0,-22*cos(a)))]
        for i in range(5):
            angle=TAU*i/5.
            flowers.append(bead(p+V(.024*sin(angle),.024*cos(angle),0),.022,
                          (CORAL,PETAL,APRICOT)[j%3],1.,10))
        flowers.append(bead(p+.014*EZ,.021,SUN,1,10))
    flowers+=[bead([0,.238,0],.064,PETAL,.89),bead([0,.243,.057],.024,SUN)]
    bunch=s.prop('Wrapped bouquet',flowers,c,r)
    s.hand(-1,bunch.point([0,-.027,0]),bunch.direction(EY),bunch.direction(EX),
        form='vessel',r=.039,name='Stems')
    stand=V(.217,h,.371)
    s.stage.put([box([0,.009,0],[.149,.018,.135],BARK),
        box([0,.078,.021],[.123,.131,.014],PINE),box([0,.029,-.011],[.125,.027,.017],GOLD)],stand)
    endpoint=bunch.point([.052,.078,.082])
    p=s.mix(stand+[0,.133,0],endpoint,tag)+V(0,.103*pulse(u,.414,.096),-.027*pulse(u,.402,.091))
    tilt=degrees(0,(-11*lift+23*display)*tag,-9*tag+6*display+8*sin(TAU*u*5)*pulse(u,.628,.081))
    card=s.prop('Florist card',[loop([0,0,0],EZ,.017,.006,.014,CORAL),
        rod([0,-.013,0],[0,-.033,0],.004,GOLD),
        box([0,-.066,0],[.105,.074,.009],MILK),
        block([0,-.062,.006],[.029,.029,.005],CORAL,degrees(z=45)),
        *[disk([k*.011,-.052,.006],EZ,.012,.006,CORAL) for k in PAIR],
        box([0,-.091,.006],[.06,.004,.003],GOLD)],p,tilt)
    hand=s.mix(card.point([.008,0,0]),bunch.point([.061,-.023,0]),wave(u,.59,.723))
    hand+=V(.091*pulse(u,.659,.047),.012*pulse(u,.66,.04),-.014*pulse(u,.667,.04))
    s.hand(1,hand,form='fruit',r=.026,close=.61-.32*pulse(u,.64,.043),name='Clip on a card')
    s.eyes(s.mix(p,[.08,1.473,1.78],wave(u,.678,.928)),.816)
    s.mark(Raise=.231,Take_card=.27,Attach=.575,Support=.743,Present=.923)
    return s.done()


def _takeaway(seed,tempo):
    s=Shot(6.28/tempo,seed,.266,-.106)
    u=s.u
    h=stall(s,.877)
    place=wave(u,.094,.328)
    click=wave(u,.329,.392)
    press=pulse(u,.38,.031)
    move=wave(u,.786,.952)
    lift=hold(u,.759,.843,.893,.962)
    straw=wave(u,.523,.682)
    insert=wave(u,.678,.773)
    s.body(.04+.021*press-.012*lift,-.019+.039*wave(u,.402,.548)-.026*insert,.009,
           9+7*press+4*move,8-16*place+18*wave(u,.407,.556)-14*straw,3*place-4*straw)
    cup=V(-.086+.078*move,h+.094*lift,.342+.081*move)
    parts=[turn_part([0,0,0],[[0,0],[0,.047],[.173,.069],[.177,.065],[.173,.059],[.013,.043],[.013,0]],MILK),
           cylinder([0,.155,0],.063,.009,TEA_BROWN),
           loop([0,.171,0],EY,.071,.007,.01,JADE),
           turn_part([0,0,0],[[.045,.052],[.045,.055],[.119,.064],[.119,.061]],JADE),
           disk([0,.081,.062],EZ,.023,.007,SUN)]
    s.prop('Takeaway cup',parts,cup)
    s.hand(-1,cup+[-.015,.084,0],EY,EX,form='vessel',r=.046,name='Cup sleeve')
    o=V(.151,h,.321)
    s.stage.put([cylinder([0,.044,0],.064,.088,GOLD),
          *[cylinder([0,.092+.009*j,0],.074,.008,MILK) for j in range(3)]],o)
    lid=s.mix(o+[0,.134,0],cup+[0,.205,0],place)-V(0,.022*click,0)
    lid+=V(0,.089*sin(PI*place),0)
    s.prop('Snap lid',[loop([0,0,0],EY,.076,.067,.012,PINE),
            loop([0,-.005,0],EY,.077,.009,.014,PINE),
            loop([0,.01,0],EY,.017,.007,.009,GOLD)],lid)
    rack=V(.266,h,.428)
    s.stage.put([cylinder([0,.068,0],.063,.136,MINT),
         *[rod([k*.024,.046,.027],[k*.035,.244,.025],.006,RED if k<0 else GOLD) for k in PAIR]],rack)
    p=s.mix(rack+[0,.044,-.024],cup+[0,.222,0],straw)+V(0,.103*sin(PI*straw)-.194*insert,0)
    s.prop('Striped straw',[rod([0,0,0],[0,.24,0],.007,MILK),
          *[cylinder([0,.239-.021*j,0],.0075,.011,CORAL,n=11) for j in range(10)]],p)
    hand=s.mix(lid+[.031,.032,0],p+[0,.216,0],wave(u,.403,.517))
    hand+=V(0,.089*pulse(u,.458,.045),-.036*pulse(u,.452,.041))
    hand=s.mix(hand,[.182,h+.161,.307],wave(u,.782,.942))+V(0,.052*pulse(u,.864,.05),0)
    s.hand(1,hand,form='fruit',r=.027,close=.48+.31*hold(u,.47,.531,.768,.803),
           name='Fit lid and straw')
    s.eyes(s.mix(lid,p+.084*EY,hold(u,.395,.472,.694,.792)),.901)
    s.mark(Align=.32,Seal=.388,Take_straw=.514,Insert=.716,Slide_forward=.933)
    return s.done()


def ribbon(s,name,a,b,width,thick,dye):
    a,b=s.v(a),s.v(b)
    s.prop(name,[box([0,0,0],[thick,1,width],dye)],(a+b)*.5,along(b-a,EZ))
    s.stage.scene['objects'][-1]['stretch']=length(b-a).tolist()


def _shoe_shine(seed,tempo):
    s=Shot(5.49/tempo,seed,.298,-.089)
    u=s.u
    h=stall(s,.897)
    o=V(-.012,h,.359)
    s.stage.put([box([0,.018,0],[.312,.036,.372],PINE),
          box([0,.069,0],[.121,.102,.198],BARK),
          box([0,.132,-.008],[.165,.032,.303],COAL),
          bead([0,.159,.08],.084,BARK,.611,23),bead([0,.16,-.041],.083,BARK,.91,21),
          box([0,.185,-.094],[.146,.104,.117],BARK),
          loop([0,.238,-.101],EY,.067,.018,.012,COFFEE_BROWN),
          cylinder([0,.229,-.103],.052,.01,INK),
          *[rod([-.043,.232,-.074+.019*j],[.045,.225,-.052+.019*j],.005,SAND) for j in range(4)],
          cylinder([.318,.022,-.01],.067,.044,GOLD),cylinder([.318,.045,-.01],.058,.006,BARK)],o)
    active=hold(u,.116,.234,.738,.816)
    phase=TAU*s.C((0,0),(.116,0),(.291,.92),(.588,3.12),(.795,4.36),(.87,4.45),(1,4.45))
    tug=active*sin(phase)
    depth=active*cos(.5*phase)
    raise_=1-hold(u,.009,.141,.781,.933)
    s.body(.046+.017*active,.026*tug,.019,14+3*active,5*tug,3*tug)
    top=o+V(0,.214+.171*raise_,.072+.026*depth-.113*wave(u,.839,.974))
    s.prop('Buffing cloth',[box([0,0,0],[.098,.007,.078],SKY)],top)
    for k in PAIR:
        p=top+V(k*(.207+.022*raise_)+.063*tug,-.072+.019*raise_-.031*k*tug,.009*tug)
        s.hand(k,p,form='fruit',r=.026,close=.827,name='Buffing cloth')
        bent=top+V(k*.081,-.032+.023*raise_,0)
        ribbon(s,'Fold '+str(k),top+.048*k*EX,bent,.078,.007,SKY)
        ribbon(s,'Tail '+str(k),bent,p,.078,.007,SKY)
    # A narrow moving highlight follows the newly exposed toe.
    s.prop('Polished toe',[bead([0,0,0],.014,SAND,.331,12)],
           o+V(.026*sin(phase),.197,.126),show=.819*s.d)
    s.eyes(o+[0,.198,.082],.895)
    s.mark(Drape=.141,Pull=.299,Polish=.542,Final_stroke=.77,Inspect=.941)
    return s.done()


def _watchmaker(seed,tempo):
    s=Shot(5.77/tempo,seed,.246,-.079)
    u=s.u
    h=stall(s,.916)
    lift=hold(u,.049,.291,.748,.953)
    glance=hold(u,.239,.402,.637,.796)
    turn=wave(u,.406,.673)
    s.body(.033-.017*lift,-.009-.037*glance,.005,9-6*lift+7*glance,
           -8+12*lift-8*turn,2+6*glance-3*turn)
    s.static([box([0,h+.009,.42],[.55,.018,.326],PINE),
              box([0,h+.022,.42],[.526,.008,.303],MOSS)])
    for k in (-1,1):
        s.static([rod([k*.219,h+.037,.302],[k*.219,h+.037,.503],.009,GOLD),
                  rod([k*.219,h+.04,.337],[k*.219,h+.04,.421],.015,PLUM)])
    p=V(-.119+.088*lift+.025*turn,1.023+.205*lift+.021*turn,.349+.017*lift+.013*turn)
    r=degrees(54-29*lift+7*turn,-8+27*turn,7-21*turn)
    parts=[disk([0,0,0],EZ,.093,.021,BRASS),disk([0,0,-.012],EZ,.081,.005,MILK),
          loop([0,0,-.016],EZ,.092,.011,.014,GOLD),loop([0,.123,0],EZ,.024,.007,.011,GOLD),
          cylinder([0,.095,0],.016,.019,GOLD),disk([0,0,.014],EZ,.076,.005,PINE),
          loop([0,0,.02],EZ,.057,.007,.009,GOLD)]
    for i in range(12):
        a=i*TAU/12
        parts.append(rod([.064*sin(a),.064*cos(a),-.017],[.075*sin(a),.075*cos(a),-.017],
                         .003 if i%3 else .004,INK))
    for a in (-.91,.947):
        parts.append(rod([0,0,-.018],[.054*sin(a),.054*cos(a),-.018],.0036,INK))
    watch=s.prop('Pocket watch',parts,p,r)
    s.prop('Sweep hand',[rod([0,-.012,-.021],[0,.062,-.021],.002,CORAL),
          disk([0,0,-.022],EZ,.006,.006,GOLD)],p,r@degrees(z=-14-6*s.t))
    s.hand(-1,watch.point([-.076,-.029,0]),form='fruit',r=.027,close=.62,name='Pocket watch')
    s.eyes(p,.91)
    eye=s.a.at(5)+V(.029,.041,.067)
    glass=s.mix([.168,1.111,.339],s.mix(eye,p,.54*lift),lift)
    glass+=V(.017*cos(TAU*u*2)*glance,.021*sin(TAU*u*2)*glance,-.009*glance)
    # Keep the rim between eye and dial, rim plane normal to the sight line.
    direction=unit(p-eye)
    lens=s.prop('Loupe',[loop([0,0,0],EZ,.064,.011,.02,INK),
             loop([0,0,.012],EZ,.065,.005,.007,GOLD),
             bead([.061,0,0],.015,GOLD)],glass,aim(direction,EY))
    axis=unit(V(.29,-.94,.283))
    handle=s.prop('Loupe handle',[rod([0,0,0],[0,.157,0],.014,BARK),
                  bead([0,.157,0],.017,GOLD)],lens.point([.061,0,0]),along(axis,EZ))
    s.hand(1,handle.point([0,.107,0]),axis,-EX,r=.026,name='Loupe grip')
    s.mark(Raise=.221,Focus=.384,Inspect_dial=.577,Tilt=.701,Lower=.946)
    return s.done()


def citrus(tone):
    return [bead([0,0,0],.054,tone,.992,16),bead([.013,.052,0],.016,LEAF,.24,9,degrees(z=17))]


def _fruit_tower(seed,tempo):
    s=Shot(6.27/tempo,seed,.293,-.132)
    u=s.u
    h=stall(s,.904)
    o=V(0,h,.411)
    offset=hold(u,.413,.589,.633,.836)
    stretch=wave(u,.746,.922)
    s.body(.061+.029*offset-.039*stretch,.068*offset,.004,15+7*offset-8*stretch,
           15*offset-6*stretch,-5*offset+3*stretch)
    s.stage.put([box([0,.018,0],[.413,.036,.359],OAK),
          box([0,.038,0],[.397,.006,.345],LEAF),
          *[box([k*.204,.049,0],[.019,.074,.356],BARK) for k in PAIR],
          *[box([0,.046,.173*k],[.408,.071,.014],SAND) for k in PAIR]],o)
    for level in range(3):
        for j in range(3-level):
            p=o+[(j-.5*(2-level))*.108,.095,.091-.094*level]
            s.stage.put(citrus(APRICOT if j%2 else SUN),p)
    s.stage.put(citrus(RED),o+[0,.183,-.065])
    ready=wave(u,.12,.371)
    for k in PAIR:
        tray=V(.299*k,h,.325)
        s.stage.put([cylinder([0,.011,0],.076,.022,PINE),loop([0,.024,0],EY,.078,.007,.014,GOLD)],tray)
        src=tray+[0,.076,0]
        dest=o+V(.054*k,.183,.03)
        fruit=s.mix(src,dest,ready)+V(0,.123*sin(PI*ready),0)
        s.prop('Middle row '+str(k),citrus(RED),fruit)
        if k<0:
            hold_=hold(u,.004,.106,.381,.538)
            p=s.mix([-.217,h+.129,.306],fruit,hold_)
            p+=V(-.035*pulse(u,.454,.062),.071*pulse(u,.452,.056),0)
            s.hand(-1,p,form='fruit',r=.046,close=.23+.719*hold_,name='Left orange')
        else:
            right=fruit
    next_=V(.291,h,.482)
    s.stage.put([cylinder([0,.011,0],.077,.022,PINE),loop([0,.024,0],EY,.078,.007,.014,GOLD)],next_)
    lift=wave(u,.595,.822)
    top=s.mix(next_+[0,.076,0],o+[0,.271,-.003],lift)
    top+=V(0,.127*sin(PI*lift),-.037*sin(PI*lift))
    s.prop('Top fruit',citrus(LIME),top)
    hand=s.mix([.224,h+.139,.322],right,wave(u,.004,.107))
    hand=s.mix(hand,top,wave(u,.387,.568))
    hand+=V(.035*pulse(u,.455,.052),.099*pulse(u,.47,.07),0)
    hand=s.mix(hand,[.221,h+.135,.331],wave(u,.84,.989))
    hand+=V(0,.063*pulse(u,.899,.051),0)
    grip=hold(u,.019,.113,.379,.451)+hold(u,.501,.576,.822,.938)
    s.hand(1,hand,form='fruit',r=.046,close=.22+.724*grip,name='Right orange and crown')
    s.eyes(s.mix(right,top,wave(u,.366,.53)),.882)
    s.mark(Lift_pair=.12,Middle_row=.371,Choose_top=.562,Crown=.822,Withdraw=.987)
    return s.done()


def _bind_book(seed,tempo):
    s=Shot(6.03/tempo,seed,.293,-.119)
    u=s.u
    h=stall(s,.874)
    o=V(0,h,.487)
    feed=wave(u,.049,.271)
    press=hold(u,.302,.451,.507,.666)
    lock=wave(u,.451,.506)
    out=wave(u,.647,.802)
    lift=wave(u,.784,.972)
    s.body(.052+.032*press-.037*lift,-.039+.061*feed-.047*out,.003,
           14+6*press-11*lift,-9+16*feed-9*out,4-7*feed+3*out)
    s.stage.put([box([0,.019,.029],[.461,.038,.222],PINE),
          box([0,.048,-.056],[.38,.021,.279],SAND),
          box([0,.135,.078],[.376,.163,.045],JADE),
          box([0,.232,.025],[.41,.047,.159],PINE),
          *[box([k*.186,.137,.019],[.036,.184,.084],JADE) for k in PAIR],
          disk([.226,.158,0],EX,.065,.049,GOLD)],o)
    bar=o+V(0,.176-.077*press,-.01)
    s.prop('Binding press',[box([0,0,0],[.324,.033,.046],IRON),
              *[rod([x,0,0],[x,.121,0],.012,STEEL) for x in (-.131,.131)]],bar)
    lever=s.prop('Binder lever',[rod([0,0,0],[0,0,-.195],.013,STEEL),
          rod([-.052,0,-.195],[.073,0,-.195],.02,BARK)],o+[.247,.158,0],degrees(39-54*press))
    centre=V(-.127+.127*feed-.013*out,h+.072+.015*(1-feed)+.157*lift,
             .34+.043*feed-.099*out+.033*lift)
    rot=degrees(-43*lift,7*(1-feed)-8*lift,4*lift)
    parts=[box([0,-.012,0],[.292,.007,.221],PINE),box([0,0,0],[.281,.02,.213],MILK),
           box([0,.011,0],[.292,.005,.221],BLUE),box([0,.016,-.005],[.119,.003,.071],CREAM),
           box([0,.018,.006],[.088,.002,.006],INK),box([0,.018,-.011],[.061,.002,.005],INK)]
    for j in range(-4,5):
        parts.append(disk([j*.03,.015,.086],EY,.006,.004,INK,n=9))
    book=s.prop('Notebook',parts,centre,rot)
    # At bottom dead centre the row of wires transfers from the press to the spine.
    rings=[loop([j*.03,0,0],EX,.022,.005,.007,GOLD,n=16) for j in range(-4,5)]
    spine=s.mix(bar+[0,-.025,0],book.point([0,.002,.094]),lock)
    s.prop('Binding rings',rings,spine,rot@degrees(y=-7*(1-feed)))
    s.hand(-1,book.point([-.131,.018,-.038]),form='fruit',r=.027,close=.573,name='Align pages')
    p=s.mix(lever.point([.017,0,-.195]),book.point([.136,.018,-.038]),wave(u,.667,.798))
    p+=V(0,.023*pulse(u,.697,.055),-.016*pulse(u,.736,.049))
    s.hand(1,p,form='fruit',r=.026,close=.74-.38*pulse(u,.726,.048),name='Lever and cover')
    s.eyes(s.mix(centre,bar,hold(u,.088,.334,.481,.712)),.884)
    s.mark(Insert=.27,Crimp=.448,Release=.594,Withdraw=.778,Inspect_binding=.958)
    return s.done()


_MARKET={
    'TicketPunch':_ticket, 'MeasureCloth':_measure, 'PatternCut':_cut_pattern,
    'CrankTill':_register, 'CutSpareKey':_key_shop, 'ShopWindow':_clean_window,
    'BouquetCard':_bouquet, 'TakeawayLid':_takeaway, 'ShoeShine':_shoe_shine,
    'WatchLoupe':_watchmaker, 'FruitDisplay':_fruit_tower, 'BindNotebook':_bind_book,
}


def market(action,seed,tempo):
    return _MARKET[action](seed,tempo)


MOVES={'market':market}
