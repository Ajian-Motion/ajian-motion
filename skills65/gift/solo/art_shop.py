"""Original counter service actions, metres, +Z toward the customer."""
from art_support import *

RASPBERRY=[.84,.125,.246]
CARAMEL=[.69,.34,.129]
COFFEE=[.30,.165,.107]
TEA=[.673,.448,.109]
FOAM=[.99,.955,.826]
LILAC=[.79,.641,.87]
PINK=[.982,.662,.661]


def counter(s,h=.868):
    s.table(h,.476,1.112,.526)
    s.static([box([0,h-.041,.741],[1.107,.021,.006],PINE),
              box([0,h-.071,.73],[.98,.012,.007],GOLD)])
    return h


def ceramic(r=.068,h=.095,tone=PINE):
    return [turn_part([0,0,0],[[0,0],[0,r*.61],[.08*h,.65*r],[.11*h,.72*r],
                 [.44*h,.91*r],[.94*h,r],[h,r],[h,.91*r],[.91*h,.907*r],[.23*h,.64*r],[.19*h,0]],tone),
            loop([0,.94*h,0],EY,r+.001,.004,.005,GOLD)]


def bun(at,r=.044,tone=GOLD):
    p=np.array(at)
    return [bead(p,r,tone,.79)]+[
          block(p+[i*.32*r,.758*r-.055*r*abs(i),0],[.078*r,.029*r,.71*r],CREAM,degrees(0,19,-i*13))
          for i in (-1,0,1)]


def _wrap_gift(seed,tempo):
    # Two independent tissue leaves, a hinged cover, and a split clasp on a
    # pre-tied ribbon. Each band bends at the bottom and the top of the box.
    s=Shot(8.85/tempo,seed,.286,-.091)
    u=s.u
    h=counter(s,.851)
    z=.36
    lid=wave(u,.352,.467)
    reach=hold(u,.478,.563,.602,.706)
    clasp=wave(u,.651,.744)
    present=wave(u,.807,.945)
    lift=s.C((0,0),(.817,0),(.889,.213),(.951,.247),(1,.239))
    nod=pulse(u,.958,.027)
    swing=s.C((0,-1),(.121,-.42),(.195,.86),(.307,1),(.439,.19),(.552,-.13),(.656,.07),(.82,0.),(1,.07))
    bend=s.C((0,8),(.139,15),(.206,10),(.275,14),(.349,9),(.473,15),(.564,21),(.664,7),
             (.752,13),(.815,15),(.912,3),(1,7))
    s.body(.013+.0028*bend+.009*nod+.067*reach,.037*swing,.008, bend+2.5*nod,11*swing,-3.1*swing)
    root=V(.006*present,h+lift,z-.059*pulse(u,.881,.047)+.079*present)
    boxparts=[box([0,.01,0],[.28,.018,.209],PINE),box([0,.019,0],[.276,.005,.198],CREAM)]
    for side in PAIR:
        boxparts+=[box([side*.136,.057,0],[.009,.11,.208],JADE),
                   box([0,.057,side*.102],[.277,.11,.008],JADE),
                   box([0,.023,side*.106],[.278,.01,.003],GOLD)]
        for k in (-1,0,1):
            c=V(k*.084,.052,.046*side)
            boxparts+=bun(c,.038,PEACH if (k+side)%3==0 else SUN)
            boxparts+=[bead(c+[0,.029,0],.012,RASPBERRY,.75)]
    s.prop('Bonbon box',boxparts,root)
    cover=s.prop('Hinged lid',[box([0,.01,-.107],[.294,.021,.218],PINE),
                     box([0,.022,-.107],[.283,.004,.207],JADE),
                     box([0,.024,-.107],[.031,.004,.213],SUN),
                     box([0,.011,-.217],[.292,.006,.003],GOLD)],
                 root+[0,.115,.106],degrees(83*(1-lid)))
    gaze=[]
    for side,lag in ((-1,0.),(1,.133)):
        fold=wave(u,.041+lag,.146+lag)
        paper=degrees(z=side*(17+163*fold))
        flap=s.prop('Tissue '+str(side),[box([.077*side,0,0],[.154,.003,.192],CREAM if side<0 else MILK),
                           box([.139*side,.002,0],[.005,.001,.192],GOLD)],
                    root+[.136*side,.108+.002*side,0],paper)
        paper_tip=flap.point([.116*side,0.,-.012])
        gaze.append(paper_tip)
        base=root+V(.15*side,.003,0)
        side_rot=degrees(z=side*90*wave(u,.555,.651))
        s.prop('Side ribbon '+str(side),[box([.0698*side,0,0],[.141,.005,.036],RASPBERRY)],
            base,side_rot)
        end=base+mv(side_rot,V(.1396*side,0,0))
        # The bows are upside down on the unfolded tail, so they lie on
        # top of the ribbon when closed. They start at a raised angle.
        end_rot=degrees(z=side*(18+51*wave(u,.548,.646)+111*clasp))
        strap=s.prop('Ribbon clasp '+str(side),[
                     box([.076*side,0,0],[.151,.005,.036],RASPBERRY),
                     loop([.115*side,-.019,0],EZ,.026,.008,.025,RASPBERRY),
                     block([.113*side,-.008,.017*side],[.083,.006,.023],RED,degrees(y=28)),
                     bead([.147*side,-.012,0],.017,GOLD,.83)],end,end_rot)
        belt=strap.point([.092*side,-.016,0])
        rest=root+V(.166*side,.077,-.014)
        if side==-1:
            hand=s.mix(paper_tip,rest,wave(u,.148,.232))
            hand+=V(0,.079*pulse(u,.183,.03),-.034*pulse(u,.183,.03))
        else:
            hand=s.mix(paper_tip,cover.point([.084,.03,-.184]),wave(u,.279,.351))
            hand+=V(.034*pulse(u,.318,.024),.046*pulse(u,.319,.025),0)
        hand=s.mix(hand,belt,wave(u,.472,.556))
        hand+=V(0,.072*pulse(u,.511,.029),0)
        hand=s.mix(hand,rest,wave(u,.743,.816))+V(0,.059*pulse(u,.777,.028),-.026*pulse(u,.773,.025))
        grip=s.C((0,.31),(.13,.34),(.276,.34),(.383,.51),(.468,.22),(.531,.2),(.56,.84),
            (.718,.75),(.747,.29),(.784,.23),(.817,.65),(1,.62))
        s.hand(side,hand,EY,-side*EX-.17*EY,form='fruit',close=grip,r=.026,name='Wrap and cradle')
    focus=s.mix(gaze[0],gaze[1],wave(u,.115,.199))
    focus=s.mix(focus,cover.point([.02,.014,-.145]),wave(u,.254,.355))
    focus=s.mix(focus,root+[0,.124,0],wave(u,.439,.543))
    s.eyes(s.mix(focus,[.1,1.49,1.82],wave(u,.855,.928)),.85)
    s.mark(First_fold=.146,Overlap=.279,Close_lid=.467,Pick_up_ribbon=.556,Clasp=.744,
           Lift=.817,Present=.944)
    return s.done()


def _gooseneck():
    kettle=[turn_part([0,0,0],[[-.083,0],[-.083,.073],[-.073,.08],[.005,.071],
                    [.061,.05],[.07,.039],[.07,0]],PINE),
            loop([0,-.076,0],EY,.08,.005,.008,GOLD),
            cylinder([0,.071,0],.054,.009,GOLD),bead([0,.085,0],.018,BARK),
            rod([.132,-.04,0],[.132,.067,0],.015,BARK)]
    for k in (-1,1):
        kettle+=[rod([.056,k*.042,0],[.132,k*.055+.012,0],.009,GOLD)]
    kettle+=line([[-.062,-.043,0],[-.109,-.04,0],[-.139,-.022,0],[-.149,.009,0],
                  [-.155,.044,0],[-.169,.06,0],[-.19,.065,0],[-.207,.057,0]],.009,GOLD)
    return kettle


def _stream(s,name,spout,height,tone,r,intervals):
    """Use the spout at emission time for the lower end of a falling stream."""
    t=s.t
    dist=np.maximum(.005,spout[:,1]-height)
    lag=np.sqrt(2*dist/9.81)
    for i,(a,b) in enumerate(intervals):
        lo=s.d*a;hi=s.d*b
        start=np.minimum(t,hi)
        stop=np.maximum(t-lag,lo)
        def flow(sample):
            p=np.stack([np.interp(sample,t,col) for col in spout.T],axis=-1)
            return p-V(0,np.minimum(4.905*(t-sample)**2,dist),0)
        p=flow(start);q=flow(stop)
        live=(t>=lo)&(t<hi+lag*.97)
        q=np.where((live&(length(q-p)>.00001))[:,None],q,p-.001*EY)
        s.rope(name+' '+str(i+1),p,q,r,tone)
        ent=s.stage.scene['objects'][-1]
        ent.update({'in':lo,'out':hi+float(np.interp(hi,t,lag))*.97})


def _pour_over(seed,tempo):
    s=Shot(6.23/tempo,seed,.274,-.099)
    u=s.u
    h=counter(s,.825)
    c=V(-.09,h,.389)
    s.stage.put([cylinder([0,.011,0],.139,.022,BARK),cylinder([0,.025,0],.119,.006,STEEL),
                 *[rod([x,.027,.089],[x,.234,.089],.009,GOLD) for x in (-.079,.079)],
                 loop([0,.227,0],EY,.093,.03,.014,PINE),
                 turn_part([0,.221,0],[[-.018,.012],[0,.04],[.018,.049],[.108,.111],[.111,.111],
                    [.111,.098],[.01,.037],[-.018,.008]],MILK),
                 loop([0,.328,0],EY,.113,.006,.009,JADE),
                 cylinder([0,.306,0],.091,.009,COFFEE),
                 loop([-.129,.278,0],EZ,.032,.01,.023,JADE),
                 loop([-.086,.093,0],EZ,.041,.011,.021,PINE)],c)
    s.stage.put(ceramic(.073,.13,JADE),c+.028*EY)
    s.prop('Coffee level',[cylinder([0,0,0],.063,.005,COFFEE)],
           c+V(0,.079+.026*wave(u,.271,.44)+.041*wave(u,.479,.858),0))
    lift=hold(u,.055,.227,.792,.975)
    bloom=hold(u,.171,.228,.312,.372)
    spiral=hold(u,.388,.465,.744,.815)
    tilt=bloom+spiral
    phase=TAU*s.C((0,0),(.21,0),(.316,.64),(.402,.65),(.453,.78),(.632,1.95),(.759,2.61),(.824,2.67),(1,2.67))
    width=.016*bloom+(.019+.038*hold(u,.45,.553,.643,.746))*spiral
    s.body(.021+.048*(1-lift)+.007*tilt,.033-.063*lift,.01,9.+4*tilt+8*(1-lift),
           14-20*lift-3.5*tilt,-3+5*lift)
    rot=degrees(0,9*(1-lift),22*bloom+27*spiral)
    tip=V(-.207,.057,0)
    origin=V(.232,h+.083,.316)
    work=c+V(.028*(1-tilt)+width*cos(phase),.478+.023*spiral-.031*tilt,width*sin(phase))
    centre=s.mix(origin,work-mv(rot,tip),lift)
    centre+=V(.042*(pulse(u,.147,.042)+pulse(u,.888,.053)),
               .078*(pulse(u,.147,.042)+pulse(u,.885,.042)),0)
    pot=s.tool(1,'Gooseneck kettle',_gooseneck(),centre,rot,grip=[.132,.018,0],r=.028,
               follow_hand=0.)
    s.hand(-1,c+[-.154,.28,0],EY,EX,close=.83,name='Filter ear')
    _stream(s,'Hot water',pot.point(tip),c[1]+.311,SKY,.0048,[(.212,.335),(.437,.771)])
    _stream(s,'Drip',s.v(c+[0,.203,0]),c[1]+.096,COFFEE,.0036,[(.266,.416),(.49,.844)])
    s.eyes(s.mix(pot.point(tip),c+[0,.305,0],hold(u,.042,.176,.777,.966)),.873)
    s.mark(Lift=.09,Bloom=.212,Rest=.35,Spiral=.437,Finish=.771,Set_down=.976)
    return s.done()


def _abacus(seed,tempo):
    s=Shot(5.87/tempo,seed,.262,-.089)
    u=s.u
    h=counter(s,.901)
    c=V(.061,h,.382)
    wood=[box([0,.006,0],[.452,.012,.294],SAND),
          box([0,.033,.034],[.446,.043,.014],BARK)]
    for k in PAIR:
        wood+=[box([k*.217,.03,0],[.018,.06,.313],PINE),
               box([0,.03,.148*k],[.45,.061,.018],PINE)]
    for j in range(-3,4):
        wood+=[rod([.057*j,.034,-.139],[.057*j,.034,.139],.004,STEEL)]
    # Local +Z points from the merchant's edge towards the customer.
    # One upper bead and four lower beads slide along each brass wire.
    moves=[(2,2,.087,.151),(0,4,.231,.304),(-1,1,.361,.419),(1,0,.499,.568)]
    path=[(0,.171,.146,-.075)]
    for j in range(-3,4):
        for n in range(5):
            upper=n==0
            z=.122 if upper else -.126+.027*(4-n)
            group=next((k for k in moves if k[0]==j and
                       (k[1]==0 if upper else n<=k[1])),None)
            tone=RASPBERRY if upper else BARK if j%2 else CARAMEL
            shape=bead([.057*j,.034,z],.022,tone,.584,14,degrees(90))
            if group:
                start,stop=group[2:]
                delta=wave(u,start,stop)*(-.064 if upper else .058)
                s.prop('Bead '+str(j)+' '+str(n),[shape],c+V(0,0,delta))
                if group[1]==n:
                    t0=z+(.012 if upper else -.012)
                    path+=[(start-.019,j*.057,.107,t0-.018),
                           (start,j*.057,.081,t0),(stop,j*.057,.081,t0+delta[-1]),
                           (stop+.017,j*.057,.109,t0+delta[-1])]
            else:
                wood.append(shape)
    s.stage.put(wood,c)
    path.sort()
    p=c+s.C(*path,(.729,.134,.139,-.015),(.876,.169,.077,-.104),(1,.176,.079,-.104))
    take=wave(u,.582,.704)
    pay=wave(u,.715,.867)
    shift=wave(u,.534,.791)
    s.body(.045+.028*shift,.028-.083*shift,-.012,15+8*pulse(u,.514,.089)+3*shift-6*pay,
           6.-15*shift+4*cos(u*TAU*1.7),-4+8*shift)
    s.hand(1,p,axis=EY+.52*EZ,inward=-EX-.45*EY,form='fruit',r=.027,
           close=.48-.19*wave(u,.59,.723),name='Count beads')
    o=V(-.225,h,.408)
    s.stage.put([cylinder([0,.011,0],.079,.022,PINE),loop([0,.024,0],EY,.078,.009,.017,GOLD),
                  box([-.174,.043,-.063],[.145,.086,.16],BARK),
                  box([-.174,.088,-.063],[.151,.009,.166],SAND),
                  box([-.174,.093,-.063],[.062,.003,.023],INK)],o)
    coin=o+V(-.174*pay,.03+.12*hold(u,.704,.789,.798,.89)+.067*pay,-.063*pay)
    # The coin disappears below the slot after the fingers release it.
    drop=wave(u,.862,.913)
    coin-=V(0,.076*drop,0)
    s.prop('Till coin',[cylinder([0,0,0],.026,.008,GOLD),loop([0,.005,0],EY,.023,.003,.002,SUN)],
           coin,degrees(90*wave(u,.72,.836)),hide=.902*s.d)
    left=s.mix(c+[-.215,.087,-.076],coin+[0,.021,0],take)
    left+=V(0,.058*pulse(u,.645,.043)+.076*drop,0)
    left=s.mix(left,o+[-.003,.088,-.081],wave(u,.891,1))
    s.hand(-1,left,form='fruit',r=.026,close=.29+.593*hold(u,.655,.717,.85,.896),name='Coin and till')
    s.eyes(s.mix(p,coin,wave(u,.514,.659)),.903)
    s.mark(Tens=.151,Ones=.304,Carry=.419,Upper_bead=.568,Take_coin=.704,Deposit=.88)
    return s.done()


def apple(r=.052,dye=RED):
    return [bead([0,0,0],r,dye,.95),rod([0,.87*r,0],[r*.17,r*1.23,0],.003,BARK),
            bead([.34*r,r*1.12,0],.32*r,LEAF,.27,14,degrees(z=21))]


def _weigh_fruit(seed,tempo):
    s=Shot(5.56/tempo,seed,.305,-.112)
    u=s.u
    h=counter(s,.808)
    c=V(0.,h,.401)
    base=[cylinder([0,.017,0],.137,.034,PINE),cylinder([0,.038,0],.12,.018,GOLD),
          box([0,.122,0],[.143,.165,.095],PINE),disk([0,.138,0],EZ,.104,.127,JADE)]
    a=wave(u,.274,.348)
    b=wave(u,.586,.673)
    compression=(a+b)+.18*pulse(u,.333,.017)+.09*pulse(u,.656,.018)
    pan=V(0,.278-.013*compression,0)
    for side in PAIR:
        base+=[disk([0,.138,side*.065],EZ,.091,.005,CREAM),loop([0,.138,side*.069],EZ,.094,.006,.007,GOLD)]
        for theta in np.linspace(-2.1,2.1,13):
            base+=[rod([.07*sin(theta),.138+.07*cos(theta),.071*side],
                     [.082*sin(theta),.138+.082*cos(theta),.071*side],.0026,INK,8)]
        s.prop('Needle '+str(side),[rod([0,-.015,0],[0,.071,0],.0045,RASPBERRY),
            disk([0,0,0],EZ,.011,.011,GOLD)],c+[0,.138,.073*side],
            degrees(z=side*(118-88*compression-9*pulse(u,.361,.025)-12*pulse(u,.687,.02))))
    s.stage.put(base,c)
    s.prop('Spring pan',[cylinder([0,-.033,0],.037,.065,STEEL),
        turn_part([0,0,0],[[0,0],[0,.09],[.035,.158],[.044,.156],[.04,.144],[.01,.083],[.01,0]],STEEL),
        loop([0,.04,0],EY,.159,.01,.008,GOLD)],c+pan)
    off=s.C((0,-.9),(.138,-1),(.319,-.16),(.432,.82),(.511,1),(.642,.28),(.754,-.103),(.869,-.59),(1,-.11))
    read=hold(u,.698,.857,.894,.981)
    s.body(.035+.04*off**2+.106*read,.056*off,.013*read,8+9*off**2+19*read,
           14*off+4*read,-5*off-5*read)
    gaze=[]
    for k,take,put in ((-1,.102,.292),(1,.432,.605)):
        o=V(k*.263,h,.326)
        s.stage.put([cylinder([0,.009,0],.091,.018,BARK),loop([0,.02,0],EY,.092,.008,.014,SAND)],o)
        shift=wave(u,take,put)
        fruit=s.mix(o+[0,.069,0],c+pan+[k*.058,.061,0],shift)
        fruit+=V(0,.149*hold(u,take,put-.094,put-.071,put),-.009*sin(PI*shift))
        s.prop('Apple '+str(k),apple(.054,RED if k<0 else LIME),fruit)
        home=V(k*.261,h+.102,.29)
        hold_fruit=hold(u,take-.096,take,put+.036,put+.155)
        p=s.mix(home,fruit,hold_fruit)
        p+=V(k*.024*pulse(u,put+.093,.045),.118*pulse(u,put+.095,.054),-.046*pulse(u,put+.095,.036))
        s.hand(k,p,form='fruit',r=.046,close=.23+.75*hold_fruit,name='Apple '+str(k))
        gaze.append(fruit)
    sel=s.mix(gaze[0],gaze[1],wave(u,.266,.407))
    s.eyes(s.mix(sel,c+[0,.138,-.073],wave(u,.629,.751)),.928)
    s.mark(First_apple=.292,Second_apple=.605,Settle=.697,Read_dial=.859)
    return s.done()


def _dessert_tower(seed,tempo):
    s=Shot(5.18/tempo,seed,.298,.091)
    u=s.u
    h=counter(s,.838)
    c=s.C((0,-.118,h,.374),(.153,-.118,h,.374),(.349,-.074,1.026,.326),(.493,-.004,1.08,.305),
          (.721,.064,1.05,.414),(.886,.056,h,.456),(1,.056,h,.456))
    rise=hold(u,.146,.436,.687,.886)
    show=wave(u,.369,.73)
    bow=hold(u,.658,.873,.913,.997)
    s.body(.054-.044*rise+.046*bow,-.048+.084*show,.003,13-10*rise+10*bow,
           -14+23*show,3.-5*show)
    parts=[cylinder([0,.02,0],.092,.04,PINE),rod([0,.017,0],[0,.333,0],.011,GOLD),
           loop([0,.357,0],EZ,.034,.008,.012,GOLD)]
    for k in PAIR:
        parts+=[rod([k*.205,.032,0],[k*.205,.154,0],.012,BARK)]
        for sign in PAIR:
            parts.append(rod([k*.17,.05,.021*sign],[k*.205,.093+.061*sign,0],.009,GOLD))
    for r,y,n in ((.185,.046,7),(.127,.204,5)):
        parts+=[cylinder([0,y,0],r,.015,MILK),loop([0,y+.009,0],EY,r,.009,.008,GOLD),
                loop([0,y-.008,0],EY,r-.006,.012,.008,JADE)]
        for j in range(n):
            a=TAU*j/n
            p=V((r-.054)*sin(a),y+.035,(r-.054)*cos(a))
            if n==7:
                parts+=[cylinder(p,.042,.042,CARAMEL),cylinder(p+.015*EY,.043,.022,CREAM),
                         bead(p+.032*EY,.033,MILK,.55),bead(p+.054*EY,.016,RED)]
            else:
                parts+=[bead(p-.009*EY,.035,PINK if j%2 else LIME,.47),
                        cylinder(p,.034,.013,MILK),bead(p+.009*EY,.035,PINK if j%2 else LIME,.47)]
    stand=s.prop('Two tier dessert stand',parts,c,degrees(y=-11+22*show+9*pulse(u,.482,.12)))
    for k in PAIR:
        p=stand.point([k*.205,.093,0])
        grip=hold(u,.006,.144,.889,.992)
        hand=s.mix(p+V(k*.039,.067,-.087),p,grip)
        s.hand(k,hand,stand.direction(EY),stand.direction(-k*EX),close=.21+.74*grip,name='Tray handles')
    s.eyes(s.mix(c+.19*EY,[.27,1.474,1.67],hold(u,.337,.526,.628,.829)),.875)
    s.mark(Grip=.144,Lift=.278,Display=.55,Offer=.726,Set_down=.886,Release=.949)
    return s.done()


def _whisk_tea(seed,tempo):
    s=Shot(5.65/tempo,seed,.271,-.096)
    u=s.u
    h=counter(s,.833)
    lift=hold(u,.042,.225,.855,.992)
    whisk=hold(u,.247,.329,.695,.775)
    a=TAU*s.C((0,0),(.246,0),(.361,1.3),(.576,4.96),(.731,7.28),(.814,7.49),(1,7.49))
    fine=.51*wave(u,.508,.694)
    dip=hold(u,.123,.294,.754,.866)
    forward=wave(u,.749,.945)
    s.body(.063-.051*lift+.003*whisk*cos(a),-.048+.041*lift-.016*whisk,.004,15-9*lift+6*whisk,
           -12+8*lift+4*forward+1.3*cos(a)*whisk,4-1.4*lift)
    c=V(-.113+.066*lift+.055*forward,h+.146*lift,.359-.061*lift+.051*forward)
    bowl=ceramic(.113,.133,PINE)+[loop([-.128,.083,0],EZ,.036,.01,.022,JADE),cylinder([0,.088,0],.093,.004,MOSS),
          loop([0,.049,0],EY,.098,.005,.008,JADE),loop([0,.053,0],EY,.099,.004,.003,GOLD)]
    s.prop('Tea bowl',bowl,c)
    s.hand(-1,c+V(-.155,.083,0),EY,EX,form='shaft',r=.026,close=.685,name='Tea bowl')
    tip=c+V(.223*(1-dip)+.048*(1-fine)*whisk*sin(a),.279-.226*dip+.035*wave(u,.677,.758),
            -.033*(1-dip)+.016*whisk*cos(a*2))
    broom=[cylinder([0,.146,0],.02,.161,SAND),loop([0,.117,0],EY,.022,.004,.011,BARK)]
    for theta in np.arange(14)*TAU/14:
        p=V(cos(theta),0,sin(theta))
        broom+=line([p*.014+.082*EY,p*.031+.041*EY,p*.033+.013*EY,p*.029],.0027,GOLD,7)
    rot=degrees(7+3*cos(2*a)*whisk,23*sin(a)*whisk,-16+8*whisk*sin(a))
    s.tool(1,'Bamboo whisk',broom,tip,rot,grip=[0,.176,0],follow_hand=0.,r=.026)
    froth=wave(u,.269,.777)
    foam=[cylinder([0,0,0],.095,.006,LIME)]
    for j in range(13):
        theta=j*2.4
        radius=.076*(.37+.63*(j%4)/3)
        foam+=[bead([radius*cos(theta),.003,radius*sin(theta)],.01+.003*(j%3),CREAM,.32,9)]
    s.prop('Foam',foam,c+V(0,.078+.028*froth,0))
    s.eyes(s.mix(tip,c+[0,.084,0],wave(u,.089,.26)),.889)
    s.mark(Raise_bowl=.202,Dip=.284,Whisk=.345,Fine_foam=.656,Withdraw=.81,Set_down=.992)
    return s.done()


def _oven_bread(seed,tempo):
    s=Shot(5.72/tempo,seed,.308,-.143)
    u=s.u
    h=.818
    s.table(h,.657,1.18,.891)
    o=V(-.039,h,.796)
    # Countertop bakery oven. The floor is just higher than the cooling stand.
    s.stage.put([box([0,.06,0],[.628,.12,.402],CLAY),box([0,.129,0],[.592,.018,.399],COFFEE),
                 box([0,.419,0],[.628,.086,.4],CLAY),box([0,.365,0],[.583,.025,.368],BARK),
                 *[rod([k*.055,.352,-.169],[k*.055,.352,.168],.011,PEACH) for k in range(-4,5)],
                 *[box([k*.291,.257,j*.178],[.046,.264,.044],CLAY) for k in PAIR for j in PAIR],
                 *[box([k*.292,.171,0],[.04,.077,.37],CLAY) for k in PAIR],
                 *[box([0,.42,k*.2],[.594,.010,.004],GOLD) for k in PAIR],
                 *[disk([k*.228,.058,-.207],EZ,.037,.024,INK) for k in PAIR],
                 *[disk([k*.228,.058,-.223],EZ,.028,.012,GOLD) for k in PAIR],
                 *[box([k*.141,.419,-.2],[.254,.027,.003],BARK) for k in PAIR]],o)
    s.static([box([-.046,h+.031,.43],[.368,.062,.306],BARK),
              *[rod([x,h+.08,.294],[x,h+.08,.561],.012,OAK) for x in np.linspace(-.21,.118,10)]])
    slide=wave(u,.067,.309)
    lever=hold(u,.31,.423,.783,.916)
    draw=wave(u,.396,.781)
    angle=degrees(y=-4-33*draw)
    bend=hold(u,.011,.303,.456,.761)
    down=wave(u,.713,.901)
    s.body(.027+.055*bend+.049*down,.018+.047*draw,.043*draw-.036*bend,
           9+14*bend-9*draw+15*down,-13+29*draw,-3+3*draw)
    centre=V(-.047+.021*sin(PI*draw),h+.148+.056*lever-.046*down,
             .562+.178*slide-.303*draw)
    # A short peel with two wooden cross grips, held on the baker's right.
    parts=[box([0,0,0],[.286,.018,.234],SAND),box([0,.003,.122],[.277,.009,.017],STEEL),
           rod([0,0,-.075],[0,.058,-.364],.016,BARK),
           rod([-.111,.032,-.245],[.067,.032,-.245],.017,OAK),
           rod([-.004,.058,-.339],[.143,.058,-.339],.017,JADE)]
    peel=s.prop('Bread peel',parts,centre,angle)
    for k,spot in ((-1,[-.063,.032,-.245]),(1,[.092,.058,-.339])):
        s.hand(k,peel.point(spot),peel.direction(EX),-EY,r=.026,name='Peel crossbar')
    loaf=[bead([0,.046,0],.099,CARAMEL,.68),bead([0,.057,0],.097,GOLD,.64)]
    for j in (-1,0,1):
        loaf+=[block([j*.044,.117-.009*abs(j),0],[.01,.006,.082],CREAM,degrees(0,27,-j*14))]
    grab=wave(u,.277,.374)
    bread=s.mix([-.047,h+.138,.74],centre+[0,.01,0],grab)
    s.prop('Scored loaf',loaf,bread,angle)
    s.eyes(bread+.044*EY,.891)
    s.mark(Slide=.122,Seat_peel=.299,Lift=.423,Draw=.548,Rest_on_rack=.91)
    return s.done()


def _flip_crepe(seed,tempo):
    s=Shot(4.96/tempo,seed,.279,.143)
    u=s.u
    h=counter(s,.816)
    base=V(.034,h,.395)
    s.stage.put([box([0,.036,0],[.357,.072,.36],PINE),
                 cylinder([0,.076,0],.149,.016,INK),loop([0,.086,0],EY,.119,.014,.008,RED),
                 disk([.103,.04,-.187],EZ,.024,.018,GOLD)],base)
    # A fixed real-time flight interval keeps the toss under normal gravity.
    take=.374*s.d
    flight=min(.496,.24*s.d)
    land=take+flight
    time=(s.t-take)/flight
    f=time.clip(0.,1.)
    catch=land/s.d
    lift=hold(u,.084,.261,.716,.925)
    load=pulse(u,.326,.043)
    spring=pulse(u,.393,.048)
    absorb=pulse(u,catch+.041,.046)
    swish=hold(u,.232,.291,.647,.734)
    s.body(.057-.039*lift+.032*load-.007*spring+.027*absorb,.018*swish,.004*spring,
           11-5*lift+4*load-2*spring+3*absorb,-9+9*spring-5*absorb,-2*swish)
    tilt=s.C((0,0),(.204,4),(.317,-13),(.381,11),(min(.446,.374+.74*flight/s.d),-3),(catch,1),
             (catch+.057,-5),(.723,4),(.904,0),(1,0))
    rot=degrees(tilt,8-9*swish,-2*swish)
    centre=base+V(-.028*lift,.099+.141*lift-.054*load+.031*spring-.057*absorb,
                   -.064*lift+.125*load-.026*spring+.031*absorb)
    parts=[turn_part([0,0,0],[[-.009,0],[-.009,.128],[.031,.155],[.034,.147],[0,.124],[0,0]],IRON),
           loop([0,.032,0],EY,.157,.009,.008,STEEL),
           rod([.124,.018,0],[.333,.049,0],.014,BARK),rod([.181,.026,0],[.333,.049,0],.021,PINE)]
    pan=s.prop('Skillet',parts,centre,rot)
    s.hand(1,pan.point([.242,.036,0]),pan.direction(EX),-EY,name='Skillet handle')
    cake=pan.point([0,.009,0])
    start=np.array([np.interp(take,s.t,col) for col in cake.T])
    stop=np.array([np.interp(land,s.t,col) for col in cake.T])
    air=s.mix(start,stop,f)+V(0,4.905*flight**2*f*(1-f),0)
    airborne=(time>=0)&(time<=1)
    cake=np.where(airborne[:,None],air,cake)
    rotation=rot@degrees(180*f)
    parts=[cylinder([0,0,0],.107,.014,CREAM),cylinder([0,-.007,0],.104,.003,GOLD),
           loop([0,-.009,0],EY,.099,.005,.002,CARAMEL)]
    for j in range(7):
        parts.append(cylinder([.063*cos(j*2.4),-.009,.062*sin(j*2.4)],.01+.004*(j%3),.002,CARAMEL,n=9))
    s.prop('Crepe',parts,cake,rotation)
    plate=V(-.252-.041*spring,h+.161+.106*lift-.035*absorb,.311+.048*lift)
    s.prop('Serving plate',[cylinder([0,0,0],.122,.014,MILK),loop([0,.008,0],EY,.123,.012,.009,JADE)],plate)
    s.palm(-1,plate+[-.025,-.008,0],EZ,EY,name='Plate')
    s.eyes(follow(cake,.096),.87,.06)
    s.mark(Loosen=.169,Draw_back=.311,Toss=.374,Catch=catch,Settle=catch+.07,Rest=.922)
    return s.done()


def _bag_bun(seed,tempo):
    s=Shot(5.49/tempo,seed,.276,-.121)
    h=counter(s,.83)
    u=s.u
    take=wave(u,.22,.318)
    release=wave(u,.703,.777)
    grip=take-release
    carry=wave(u,.346,.681)
    c=V(.194,h,.407)
    tray=[box([0,.015,0],[.346,.029,.313],BARK),box([0,.033,0],[.33,.008,.301],MILK)]
    for k in PAIR:
        tray+=[box([.165*k,.041,0],[.019,.049,.318],OAK),
               box([0,.041,.15*k],[.339,.05,.016],OAK)]
    for x in (-.105,0,.105):
        for z in (-.067,.068):
            if x==0 and z<0:continue
            tray+=bun([x,.076,z],.05,CARAMEL if z>0 else GOLD)
    s.stage.put(tray,c)
    o=V(-.144,h,.358)
    bag=[box([0,.006,0],[.184,.012,.158],BARK),loop([-.111,.164,0],EZ,.032,.008,.014,PINE)]
    for k in PAIR:
        bag+=[box([k*.091,.103,0],[.006,.206,.16],SAND),
             box([0,.103,k*.079],[.187,.206,.005],SAND),
             box([0,.19,k*.082],[.183,.014,.003],PINE),
             disk([0,.098,k*.083],EZ,.046,.004,JADE),
             bead([0,.098,k*.085],.029,GOLD,.71)]
    s.stage.put(bag,o)
    p=s.C((0,.18,1.145,.338),(.119,.194,1.028,.34),(.21,.194,h+.076,.34),
          (.318,.194,h+.076,.34),(.444,.124,1.172,.34),(.575,-.09,1.208,.362),
          (.659,-.144,1.158,.358),(.723,-.144,1.107,.358),(.824,-.128,1.174,.348),
          (.957,.145,1.086,.302),(1,.151,1.076,.304))
    s.body(.022+.056*pulse(u,.251,.127)+.029*carry,.042-.081*carry,.016,
           9+11*pulse(u,.24,.127)+6*carry,11-26*carry+18*wave(u,.802,.998),-5+8*carry)
    # Two spring arms pivot at one shared grip. The jaws follow the pastry.
    rot=degrees(0,0,-19-13*carry)
    pivot=p+mv(rot,EY*.245)
    for k in PAIR:
        fan=rot@degrees(x=k*(17-6.7*grip))
        s.prop('Tong arm '+str(k),[rod([0,0,0],[0,-.24,0],.007,STEEL),
            rod([0,-.009,0],[0,-.091,0],.012,PINE),box([0,-.238,0],[.05,.041,.01],STEEL)],
            pivot,fan)
    s.hand(1,pivot-mv(rot,.046*EY),mv(rot,EY),-EX,r=.026,close=.53+.45*grip,name='Bread tongs')
    s.hand(-1,o+[-.139,.165,0],form='fruit',r=.026,close=.59,name='Bag edge')
    centre=s.mix(c+[0,.076,-.067],p,wave(u,.199,.25))
    fall=((s.t-.731*s.d).clip(0)*4.43)**2*.25
    centre=np.where((u>=.731)[:,None],o+V(0,np.maximum(.052,.277-fall),0),centre)
    s.prop('Milk bun',bun([0,0,0],.05,SUN),centre)
    s.eyes(s.mix(p,o+[0,.13,0],hold(u,.477,.605,.833,.974)),.87)
    s.mark(Open_tongs=.135,Grip_bun=.302,Lift=.372,Over_bag=.657,Release=.731,Clear=.842)
    return s.done()


def _shake_soda(seed,tempo):
    s=Shot(5.21/tempo,seed,.289,-.151)
    u=s.u
    h=counter(s,.847)
    c=V(.072,h,.351)
    for k in PAIR:
        s.stage.put(ceramic(.041,.16,MILK)+[cylinder([0,.145,0],.034,.004,PEACH),
                  rod([0,.08,0],[.032,.211,0],.004,RED)],[-.266+.062*k,h,.351])
    s.static([cylinder([.072,h+.008,.351],.094,.016,PINE)])
    lift=hold(u,.173,.323,.791,.956)
    cap=wave(u,.042,.154)
    beat=hold(u,.32,.381,.488,.574)+hold(u,.573,.631,.746,.801)
    a=TAU*s.C((0,0),(.306,0),(.412,1.29),(.549,3.1),(.597,3.18),(.778,5.68),(.83,5.91),(1,6.68))
    twist=hold(u,.477,.584,.802,.921)
    p=c+V(.094*lift+.031*beat*sin(a)-.067*twist,
            .139+.311*lift+.041*beat*sin(a+.22)-.012*twist,
            -.095*lift+.031*beat*cos(a))
    rot=degrees(-6*lift+5*beat*cos(a),4*lift,-42*lift-26*twist+9*beat*sin(a))
    s.body(.049-.023*lift+.003*beat*sin(a),.018+.029*lift-.029*twist,.016*lift,
        13-15*lift+.65*beat*sin(a),7+15*lift-25*twist+1.5*beat*cos(a),-5*lift+5*twist)
    body=[turn_part([0,0,0],[[-.123,0],[-.123,.047],[-.114,.048],[.064,.067],[.081,.068],
             [.081,.063],[.075,.062],[-.112,.044],[-.112,0]],STEEL),
          loop([0,-.052,0],EY,.055,.004,.035,PINE),loop([0,.073,0],EY,.07,.006,.01,GOLD)]
    head=[turn_part([0,0,0],[[-.012,0],[-.012,.07],[.006,.07],[.041,.041],[.048,.029],
                 [.071,.029],[.071,0]],PINE),cylinder([0,.063,0],.036,.029,GOLD)]
    shaker=s.prop('Shaker tin',body,p,rot)
    lid=s.prop('Shaker top',head,shaker.point(V(0,.081+.131*(1-cap),0)),rot)
    s.hand(-1,shaker.point([0,-.077,0]),shaker.direction(EY),shaker.direction(EX),
           form='vessel',r=.046,name='Lower cup')
    s.hand(1,lid.point([0,.046,0]),lid.direction(EY),lid.direction(-EX),form='vessel',r=.034,name='Cap')
    s.eyes(s.mix(p,[.26,1.367,1.42],hold(u,.172,.288,.741,.876)),.69)
    s.mark(Seal=.154,Raise=.279,Shake=.393,Pause=.563,Second_shake=.689,Land=.956)
    return s.done()


def _cloche(seed,tempo):
    s=Shot(5.03/tempo,seed,.273,-.105)
    h=counter(s,.884)
    u=s.u
    lift=hold(u,.133,.363,.663,.826)
    move=wave(u,.364,.711)
    offer=wave(u,.704,.911)
    bow=hold(u,.737,.894,.917,1.)
    s.body(.044-.016*lift+.033*bow,.009+.046*move-.079*offer,.019*lift,
          11-9*lift+11*bow,-9+26*move-25*offer,4-9*move+5*offer)
    c=V(-.08+.031*offer,h,.382+.108*offer)
    plate=[cylinder([0,.019,0],.187,.038,PINE),loop([0,.038,0],EY,.187,.01,.009,GOLD),
           cylinder([0,.041,0],.165,.009,MILK),loop([-.135,.066,-.14],EZ,.035,.009,.019,GOLD)]
    for j in range(8):
        a=j*TAU/8
        plate+=apple_slice(V(.103*sin(a),.065,.102*cos(a)),j)
    plate+=[bead([0,.08,0],.091,CARAMEL,.63),
            bead([0,.106,0],.063,GOLD,.49),
            *[block([j*.033,.136-.005*abs(j),0],[.009,.005,.073],CREAM,degrees(0,24,-j*15))
              for j in (-1,0,1)]]
    s.prop('Dinner plate',plate,c)
    cover=[turn_part([0,0,0],[[0,.147],[0,.155],[.041,.152],[.077,.141],[.103,.119],
            [.13,.082],[.143,.048],[.145,0],[.138,0],[.131,.054],[.107,.099],[.082,.126],
            [.047,.14],[0,.147]],STEEL),
            loop([0,.007,0],EY,.157,.009,.014,GOLD),cylinder([0,.158,0],.014,.035,PINE),
            bead([0,.183,0],.032,GOLD,.69)]
    p=V(-.08+.408*move,h+.046+.242*lift-.046*move,.382+.023*move)
    dome=s.prop('Cloche',cover,p,degrees(-7*lift,0,-14*lift*move))
    knob=dome.point([0,.174,0])
    hand=s.mix([.162,1.05,.272],knob,wave(u,.002,.123))
    hand=s.mix(hand,[.16,1.129,.324],wave(u,.832,.987))+V(0,.064*pulse(u,.903,.048),0)
    s.hand(1,hand,form='fruit',r=.03,close=.26+.59*hold(u,.076,.133,.832,.908),name='Cloche knob')
    s.hand(-1,c+[-.165,.068,-.14],EY,EX,r=.026,name='Serving platter')
    s.eyes(s.mix(c+[0,.1,0],[.066,1.418,1.81],hold(u,.388,.567,.684,.884)),.844)
    s.mark(Grasp=.119,Reveal=.35,Present=.556,Park_lid=.826,Slide_plate=.911)
    return s.done()


def apple_slice(c,i):
    return [bead(c,.031,RED if i%2 else LEAF,.725,12),
            bead(c+.017*EY,.02,LIME if i%2 else GOLD,.47,10)]


def _citrus_press(seed,tempo):
    s=Shot(5.44/tempo,seed,.295,-.122)
    u=s.u
    h=counter(s,.804)
    o=V(-.04,h,.414)
    load=s.C((0,0),(.116,0),(.268,.39),(.47,1),(.543,.965),(.615,1),(.697,.87),(.884,0),(1,0))
    juice=wave(u,.34,.674)
    release=wave(u,.802,.983)
    s.body(.017+.083*load+.017*release,.01+.054*load-.059*release,.006+.015*load,
           7+16*load+5*release,6+9*load-19*release,-3-5*load)
    # Small rack press, with a single lever driving plunger and squeezed half.
    s.stage.put([box([0,.026,0],[.323,.052,.313],PINE),
          cylinder([0,.051,-.049],.084,.01,GOLD),box([0,.273,.097],[.078,.465,.067],PINE),
          box([.035,.464,.014],[.163,.082,.239],JADE),disk([.095,.447,-.108],EZ,.051,.031,PINE),
          disk([.095,.447,-.134],EZ,.029,.022,GOLD),
          rod([0,.256,.105],[0,.256,-.032],.029,PINE),
          turn_part([0,.236,-.044],[[0,.009],[.019,.024],[.067,.112],[.073,.113],[.072,.102],[.029,.019],[0,.006]],STEEL),
          loop([0,.31,-.044],EY,.114,.008,.008,GOLD)],o)
    pan=o+[0,.31,-.044]
    s.prop('Orange half',[turn_part([0,0,0],[[0,0],[0,.081],[.015,.078],[.045,.061],
              [.068,.036],[.073,0]],PEACH),loop([0,.004,0],EY,.083,.009,.006,SUN)],pan)
    s.stage.scene['objects'][-1]['stretch']=(1-.66*juice).tolist()
    head=pan+V(0,.098-.024*wave(u,.132,.351)-.048*juice+.101*wave(u,.653,.891),0)
    s.prop('Press head',[cylinder([0,.011,0],.091,.022,INK),cylinder([0,.12,0],.023,.223,STEEL),
           cylinder([0,.022,0],.067,.015,GOLD)],head)
    handle=s.prop('Press lever',[rod([0,0,0],[.249,0,0],.013,GOLD),
           rod([.169,0,0],[.271,0,0],.022,BARK),bead([.273,0,0],.023,BARK)],
           o+[.095,.447,-.137],degrees(z=56-84*load))
    s.hand(1,handle.point([.226,0,0]),handle.direction(EX),V(-.56,-.79,.22),r=.026,name='Lever grip')
    cup=o+V(-.181*release,.057+.083*release,-.049-.021*release)
    s.prop('Juice mug',ceramic(.063,.132,MILK)+[loop([-.078,.078,0],EZ,.035,.009,.021,JADE)],cup)
    s.prop('Pressed juice',[cylinder([0,0,0],.056,.007,PEACH)],cup+V(0,.072+.048*juice,0))
    _stream(s,'Juice',s.v(o+[0,.236,-.044]),h+.134,PEACH,.006,[(.375,.682)])
    s.hand(-1,cup+[-.106,.077,0],EY,EX,r=.026,name='Cup handle')
    s.eyes(s.mix(pan, cup+.126*EY,wave(u,.447,.769)),.89)
    s.mark(Pull=.16,Press=.348,Juice_flows=.375,Squeeze=.615,Release=.696,Take_cup=.907)
    return s.done()


def _soft_serve(seed,tempo):
    s=Shot(5.94/tempo,seed,.274,-.083)
    u=s.u
    h=counter(s,.82)
    o=V(-.024,h,.342)
    lift=hold(u,.053,.257,.751,.942)
    open_=hold(u,.173,.311,.688,.793)
    fill=wave(u,.303,.76)
    orbit=TAU*2.61*fill
    clear=wave(u,.739,.928)
    s.body(.028-.011*lift+.006*sin(orbit),-.038+.058*lift,.015*lift,
           9-3*lift+3*open_,-12+19*open_-5*clear,3-5*open_)
    s.stage.put([box([0,.026,.114],[.405,.052,.36],PINE),
           box([.137,.31,-.061],[.052,.535,.053],JADE),
           box([.087,.547,.008],[.263,.118,.222],MILK),
           box([.079,.591,-.108],[.238,.027,.011],PINK),
           box([.083,.561,.126],[.253,.038,.014],PINK),
           disk([.033,.534,-.107],EZ,.029,.017,GOLD),
           disk([.185,.547,-.106],EZ,.038,.027,PINE),
           cylinder([0,.492,0],.056,.044,STEEL),
           turn_part([0,.438,0],[[0,.013],[.011,.019],[.046,.035],[.047,0]],PINE),
           *[box([x,.055,.017],[.008,.011,.138],STEEL) for x in np.linspace(-.136,.136,11)]],o)
    # The cone drops as the layers rise so the nozzle clears the last curl.
    radius=.023*open_*(1.-fill)
    cone=o+V(-.249*(1.-lift)+radius*cos(orbit),.194+.228*lift-.136*fill+.266*clear,
             -.028*(1.-lift)+radius*sin(orbit)-.009*clear)
    s.prop('Wafer cone',[turn_part([0,0,0],[[-.168,.003],[-.03,.057],[-.026,.067],[0,.067],[0,.061],
             [-.15,.003]],GOLD),loop([0,-.016,0],EY,.068,.006,.012,CARAMEL),
             *[loop([0,-.052-i*.023,0],EY,.051-i*.0097,.004,.005,CARAMEL,n=12) for i in range(4)]],cone)
    for j in range(4):
        size=.065-.011*j
        start=j/4
        t=wave(fill,start,start+.25)
        p=cone+V(.004*sin(2.1*j),.009+.03*j,.005*cos(2.1*j))
        s.prop('Swirl '+str(j),[bead([0,0,0],size,PINK if j%2 else MILK,.405+j*.111)],p)
        s.stage.scene['objects'][-1]['stretch']=V(t,t,t).tolist()
    s.prop('Soft serve curl',[bead([0,0,0],.014,MILK,1.89,basis=degrees(z=21))],cone+[.006,.116,.002])
    last=wave(fill,.834,1)
    s.stage.scene['objects'][-1]['stretch']=V(last,last,last).tolist()
    out=o+[0,.438,0]
    s.rope('Fresh cream',out,cone+V(0,.123*fill,0),.012,PINK)
    s.stage.scene['objects'][-1].update({'in':.289*s.d,'out':.741*s.d})
    lever=s.prop('Freezer handle',[rod([0,0,0],[.134,0,0],.012,STEEL),
                 bead([.158,0,0],.033,PINK,1.1)],o+[.185,.547,-.128],degrees(z=29-74*open_))
    p=lever.point([.158,0,0])
    p=s.mix(p,[.234,1.063,.206],wave(u,.804,.964))
    s.hand(1,p,form='fruit',r=.034,close=.67-.38*clear,name='Freezer handle')
    s.hand(-1,cone+[0,-.08,0],form='vessel',r=.033,close=.83,name='Cone')
    s.eyes(s.mix(cone,out,hold(u,.053,.234,.67,.81)),.821)
    s.mark(Align=.251,Open=.292,Wind=.466,Curl=.697,Close=.77,Present=.954)
    return s.done()


def _noodle_sieve(seed,tempo):
    s=Shot(5.95/tempo,seed,.286,-.136)
    u=s.u
    h=counter(s,.859)
    pot=V(.109,h,.395)
    bowl=V(-.186,h,.368)
    s.stage.put([cylinder([0,.022,0],.157,.044,INK),
        turn_part([0,.048,0],[[0,0],[0,.123],[.031,.139],[.176,.14],[.177,.131],[.014,.131],[.014,0]],STEEL),
        loop([0,.22,0],EY,.147,.012,.018,PINE),cylinder([0,.122,0],.134,.007,SKY),
        loop([.165,.189,0],EZ,.036,.009,.018,PINE)],pot)
    s.stage.put(ceramic(.126,.132,JADE)+[cylinder([0,.074,0],.106,.004,TEA),
        loop([-.086,.105,-.101],EZ,.031,.009,.019,PINE)],bowl)
    up=hold(u,.078,.26,.831,.985)
    beat=hold(u,.251,.296,.427,.495)
    a=TAU*(u-.25)*9.
    cross=hold(u,.467,.661,.79,.973)
    tilt=hold(u,.596,.728,.788,.905)
    pour=wave(u,.667,.759)
    s.body(.045-.025*up+.022*cross,.031-.085*cross,.013,11-5*up+7*cross+2*beat*sin(a),
           9-26*cross,-4+7*cross)
    rot=degrees(y=10+24*cross)@degrees(x=-110*tilt)@degrees(z=4+4*beat*sin(a))
    p=pot+V(-.252*cross,.199+.224*up+.036*beat*sin(a)-.06*cross,
              .014-.037*up+.072*cross)-mv(rot,.098*EY)
    sieve=[loop([0,.098,0],EY,.093,.008,.011,GOLD),
           loop([0,.048,0],EY,.082,.004,.007,STEEL),loop([0,.003,0],EY,.061,.005,.009,STEEL),
           rod([.081,.094,0],[.273,.16,0],.012,STEEL),
           rod([.142,.115,0],[.286,.166,0],.017,BARK)]
    for t in np.arange(14)*TAU/14:
        v=V(sin(t),0,cos(t))
        sieve+=line([v*.09+.096*EY,v*.08+.051*EY,v*.06,0.*EY],.0028,STEEL,7)
    basket=s.prop('Wire strainer',sieve,p,rot)
    s.hand(1,basket.point([.225,.144,0]),basket.direction(V(1,.347,0)),V(-.28,-.94,.26),
           r=.026,name='Strainer',solver='offset',mode='power')
    s.hand(-1,bowl+[-.113,.106,-.101],EY,EX,name='Soup bowl')
    noodles=[bead([0,0,0],.066,CREAM,.57)]
    for j in range(5):
        noodles+=[loop([.011*sin(1.63*j),.009*j,.012*cos(1.9*j)],EY,.052-.002*j,.01,.01,SUN)]
    c=s.mix(basket.point(V(0,.052+.066*wave(u,.663,.706),0)),bowl+[0,.083,0],pour)
    s.prop('Noodles',noodles,c,degrees(x=-110*tilt*(1-pour),z=8*pour))
    for j in range(4):
        x=.031*sin(j*1.61)
        _stream(s,'Drain '+str(j),basket.point([x,.002,.041*cos(j*1.37)]),h+.122,SKY,.0033,
                [(.177+.023*j,.293+.046*j)])
    s.eyes(s.mix(p,bowl+.129*EY,hold(u,.477,.63,.805,.948)),.878)
    s.mark(Lift=.115,Drain=.233,Shake=.358,Cross=.537,Tip=.707,Serve=.769,Return=.981)
    return s.done()


def _turn_sign(seed,tempo):
    s=Shot(4.49/tempo,seed,.277,-.115)
    u=s.u
    pivot=V(0,1.312,.418)
    flip=wave(u,.186,.67)
    latch=wave(u,.766,.871)
    rise=hold(u,.12,.286,.774,.95)
    s.body(.036-.028*rise,.036-.044*rise,-.013,8-5*rise,8-12*flip,-4+6*flip)
    for k in PAIR:
        s.static([box([.323*k,.774,.425],[.041,1.548,.045],PINE),
            box([.323*k,.036,.425],[.093,.072,.373],BARK),
            box([.323*k,1.55,.425],[.072,.034,.066],GOLD)])
    s.static([box([0,1.506,.425],[.666,.047,.043],PINE),
              rod([-.333,1.312,.418],[.333,1.312,.418],.012,GOLD),
              box([.303,1.419,.402],[.053,.033,.058],GOLD)])
    board=[box([0,0,0],[.526,.269,.036],BARK),box([0,0,.02],[.489,.238,.01],MILK),
           box([0,0,-.02],[.489,.238,.01],JADE),
           loop([0,0,-.028],EZ,.091,.028,.01,MILK),
           *[block([0,0,.029],[.037,.229,.012],RED,degrees(z=k*45)) for k in PAIR]]
    for k in PAIR:
        for side in PAIR:
            board+=[disk([k*.181,0.,side*.028],EZ,.019,.011,GOLD),
                    box([k*.152,.099,side*.028],[.111,.009,.006],GOLD),
                    box([k*.152,-.099,side*.028],[.111,.009,.006],GOLD)]
    sign=s.prop('Trading sign',board,pivot,degrees(180*flip))
    lock=pivot+V(.303-.06*latch,.107,-.051)
    s.prop('Keeper',[rod([-.047,0,0],[.042,0,0],.009,GOLD),
          rod([0,0,0],[0,0,-.038],.008,INK),bead([0,0,-.038],.016,BARK)],lock)
    edge=sign.point([.155,-.129,-.007])
    hand=s.mix([.251,1.062,.261],edge,wave(u,.013,.166))
    hand=s.mix(hand,lock+[0,0,-.042],wave(u,.66,.75))+V(0,.026*pulse(u,.717,.043),-.033*pulse(u,.715,.036))
    hand=s.mix(hand,[.238,1.122,.293],wave(u,.887,.998))
    s.hand(1,hand,form='fruit',r=.027,close=.29+.39*hold(u,.101,.186,.873,.979),name='Turn and latch')
    s.hand(-1,[-.323,1.189,.407],EY,EX,on=hold(u,.002,.226,.834,1.),name='Door post')
    s.eyes(s.mix(edge,lock,wave(u,.581,.756)),.854)
    s.mark(Grip=.172,Flip=.43,Open=.67,Latch=.871,Release=.954)
    return s.done()


def _cotton_candy(seed,tempo):
    s=Shot(6.45/tempo,seed,.296,-.069)
    u=s.u
    h=counter(s,.823)
    centre=V(-.037,h,.453)
    on=hold(u,.049,.127,.762,.834)
    wind=hold(u,.178,.261,.679,.774)
    grow=wave(u,.198,.747)
    pose=wave(u,.755,.955)
    a=TAU*s.C((0,0),(.185,0),(.356,.558),(.631,1.746),(.788,2.18),(1,2.18))
    s.body(.031+.014*wind-.022*pose,.014+.029*wind*cos(a)-.03*pose,.003,8+6*wind-7*pose,
           -4+9*wind*cos(a)+12*pose,-3*wind*sin(a))
    base=[box([0,.049,0],[.392,.098,.356],PINK),box([0,.066,-.18],[.361,.061,.009],MILK),
          cylinder([0,.117,0],.185,.052,STEEL),cylinder([0,.181,0],.058,.081,INK),
          turn_part([0,.119,0],[[0,.152],[.025,.212],[.077,.239],[.113,.246],[.111,.231],
                 [.068,.222],[.034,.189],[.015,.154]],STEEL),loop([0,.233,0],EY,.247,.017,.019,PINE),
          *[disk([.079+j*.033,.07,-.19],EZ,.011,.005,GOLD) for j in range(3)]]
    s.stage.put(base,centre)
    s.prop('Spinner',[cylinder([0,0,0],.054,.018,RASPBERRY),
                 box([0,.01,0],[.097,.004,.023],PINK)],centre+[0,.223,0],ry(5*a))
    lever=s.prop('Power switch',[rod([0,0,0],[0,.086,0],.007,PINE),bead([0,.087,0],.022,RED)],
                 centre+[-.189,.076,-.166],degrees(z=36-51*on))
    s.hand(-1,lever.point([0,.087,0]),form='fruit',r=.026,close=.543,name='Switch')
    p=centre+V(.137*(1-wind)+.131*wind*cos(a)-.066*pose,.37-.148*wind+.113*grow+.091*pose,
             -.093*(1-wind)+.116*wind*sin(a)+.075*pose)
    # The stick passes through the growing candy and rolls around its own axis.
    stem=unit(V(.81-.48*pose,.491-1.46*pose,-.316+.113*pose))
    grip=p+.221*stem
    s.hand(1,grip,stem,-EY-.56*EX,r=.026,name='Candy stick',mode='power')
    basis=along(stem,EZ)@ry(1.93*a)
    s.prop('Paper stick',[rod([0,-.024,0],[0,.287,0],.008,SAND)],p,basis)
    fluff=[bead([0,0,0],.104,PINK,1.32)]
    for j in range(6):
        t=TAU*j/6.
        fluff+=[bead([.057*cos(t),.03*sin(t*2),.057*sin(t)],.065,
                    PINK if j%2 else LILAC,1.31,15)]
    s.prop('Candy floss',fluff,p,basis)
    s.stage.scene['objects'][-1]['stretch']=V(grow,grow,grow).tolist()
    s.eyes(s.mix(p,[.18,1.487,1.825],wave(u,.874,.98)),.803)
    s.mark(Start_machine=.123,Collect=.24,Wind=.474,Build_up=.65,Switch_off=.831,Show=.951)
    return s.done()


def _pipe_cake(seed,tempo):
    s=Shot(6.62/tempo,seed,.28,-.104)
    u=s.u
    h=counter(s,.827)
    c=V(-.029,h,.392)
    cake=[cylinder([0,.021,0],.127,.042,PINE),cylinder([0,.061,0],.056,.052,GOLD),
          cylinder([0,.091,0],.187,.017,PINE),cylinder([0,.135,0],.152,.071,CARAMEL),
          cylinder([0,.184,0],.153,.041,CREAM),cylinder([0,.164,0],.155,.011,PINK),
          cylinder([0,.201,0],.154,.017,LILAC)]
    for j in range(5):
        t=TAU*j/5
        cake.append(bead([.049*sin(t),.226,.049*cos(t)],.025,RED,1.051))
        cake.append(bead([.051*sin(t),.251,.049*cos(t)],.015,LEAF,.18))
    s.stage.put(cake,c)
    n=11
    phases=[.143+.069*j for j in range(n)]
    # A short pressure pulse at each stop leaves one scalloped rosette.
    keys=[(0,0),(.139,0)]
    press=0.
    for j,t in enumerate(phases):
        if j:keys+=[(t,j)]
        keys+=[(t+.024,j)]
        squeeze=wave(u,t,t+.027)
        press=press+pulse(u,t+.014,.018)
        a=TAU*j/n
        point=c+V(.113*cos(a),.211,.113*sin(a))
        shape=[bead([0,.013,0],.026,MILK,.67,11),bead([0,.03,0],.012,MILK,1.11,11)]
        for k in range(4):
            shape.append(bead([.016*sin(k*PI/2),.012,.016*cos(k*PI/2)],.014,MILK,1.01,10))
        s.prop('Rosette '+str(j+1),shape,point)
        s.stage.scene['objects'][-1]['stretch']=V(squeeze,squeeze,squeeze).tolist()
    a=TAU/n*s.C(*keys,(1,n-1))
    working=hold(u,.017,.127,.866,.982)
    pulse_up=.043*press
    s.body(.026+.033*working+.009*sin(a),.013+.042*cos(a),-.013*working,
           7+6*working+4*sin(a),4+12*cos(a),-4*cos(a))
    tip=c+V(.113*cos(a)+.058*(1-working),.394-.133*working-pulse_up,.113*sin(a)-.041*(1-working))
    rot=degrees(-9,0,-21-4*press)
    bag=s.prop('Icing bag',[turn_part([0,0,0],[[0,.004],[.048,.014],[.062,.024],[.19,.059],
                    [.225,.044],[.249,.023],[.287,.047],[.289,0]],MILK),
                    turn_part([0,0,0],[[0,.008],[.047,.018],[.05,0]],STEEL),
                    loop([0,.24,0],EY,.031,.008,.014,RED)],tip,rot)
    s.hand(-1,bag.point([-.011,.081,0]),bag.direction(EY),bag.direction(EX),form='vessel',r=.027,close=.783,name='Guide nozzle')
    s.hand(1,bag.point([.013,.18,0]),bag.direction(EY),bag.direction(-EX),form='vessel',r=.042,
           close=.62+.341*press,name='Squeeze bag')
    s.eyes(tip,.84)
    s.mark(Aim=.098,First_rosette=.161,Halfway=.51,Complete_ring=.86,Inspect=.958)
    return s.done()


def _scan_cereal(seed,tempo):
    s=Shot(4.88/tempo,seed,.271,-.116)
    u=s.u
    h=counter(s,.882)
    o=V(.298,h,.558)
    # Customer-facing display, hand scanner dock and checkout pad.
    s.stage.put([box([0,.021,0],[.304,.042,.217],PINE),
         box([.076,.126,0],[.047,.218,.045],INK),
         box([.039,.261,0],[.224,.114,.046],JADE),
         box([.039,.261,.026],[.192,.092,.012],INK),
         box([0,.05,0],[.264,.014,.176],MILK),
         *[box([.039*j,.061,-.055+.052*k],[.03,.011,.041],GOLD if j==2 else STEEL)
             for k in range(3) for j in range(-2,3)]],o)
    s.static([box([-.106,h+.006,.414],[.514,.012,.342],PINE),
              box([-.106,h+.013,.414],[.481,.005,.309],ICE)])
    digits=[]
    for j,n in enumerate(('1','2','0')):
        for idx in {'1':(1,2),'2':(0,1,3,4,6),'0':(0,1,2,4,5,6)}[n]:
            x,y=[(0,.033),(.019,.016),(.019,-.016),(0,0),(-.019,-.016),(-.019,.016),(0,-.033)][idx]
            # Viewed from +Z, the customer's right is world -X.
            digits.append(box([.039+.06*(1-j)-x,.261+y,.034],
                         [.038,.006,.004] if idx in (0,3,6) else [.006,.033,.004],LIME))
    s.prop('Total',digits,o,show=.55*s.d)
    lift=hold(u,.077,.278,.698,.883)
    arc=hold(u,.185,.358,.587,.777)
    forward=wave(u,.563,.849)
    scan=wave(u,.389,.55)
    s.body(.043-.031*lift+.014*forward,-.048+.06*arc+.035*forward,.009,
           12-8*lift+4*forward,-14+15*arc+22*forward,4-6*arc)
    pack=V(-.206+.116*lift+.225*forward,h+.129+.116*lift,.31+.047*lift+.144*forward)
    rot=degrees(4*lift,13*lift-5*forward,9*arc)
    parts=[box([0,0,0],[.122,.226,.143],JADE),
           box([0,.079,0],[.123,.044,.144],SUN),
           box([0,-.087,0],[.124,.016,.147],CREAM),
           disk([0,-.003,.074],EZ,.041,.005,CREAM),disk([0,-.003,.077],EZ,.023,.004,RED),
           box([.062,.003,0],[.004,.096,.127],MILK)]
    for j in range(13):
        parts.append(box([.065,.004,.0084*(j-6)],[.003,.076,.002+(j%3)*.001],INK))
    carton=s.prop('Grocery carton',parts,pack,rot)
    palm=carton.point([-.062,0,0])
    s.palm(-1,palm,carton.direction(EZ),carton.direction(EX),name='Turn carton')
    end=carton.point(V(.067,-.031+.063*scan,0))
    grip=V(.298-.091*arc,h+.168+.036*arc,.271+.021*arc)
    direction=s.mix([-.23,.15,.973],end-(grip+.059*EY),arc)
    direction=s.mix(direction,[-.41,.116,.89],wave(u,.619,.817))
    basis=aim(direction)
    scanner=s.prop('Barcode reader',[rod([0,-.067,0],[0,.036,0],.019,INK),
             box([0,.064,.022],[.072,.069,.128],PINE),
             box([0,.065,.086],[.057,.039,.006],COAL),box([0,.066,.09],[.047,.012,.004],RED),
             box([0,.025,.023],[.027,.022,.019],RASPBERRY)],grip,basis)
    s.hand(1,grip,scanner.direction(EY),-EX,name='Barcode reader',r=.026)
    s.rope('Scan light',scanner.point([0,.066,.091]),end,.0033,RASPBERRY)
    s.stage.scene['objects'][-1].update({'in':s.d*.385,'out':s.d*.551})
    s.prop('Scan stripe',[box([0,0,0],[.004,.006,.116],RED)],end,rot,show=.385*s.d,hide=.551*s.d)
    s.eyes(s.mix(pack,o+[0,.251,0],hold(u,.558,.716,.777,.883)),.873)
    s.mark(Raise_carton=.226,Aim=.36,Scan=.423,Display_total=.55,Set_aside=.883)
    return s.done()


_SHOP={
    'WrapGift':_wrap_gift, 'PourOver':_pour_over, 'AbacusSale':_abacus,
    'WeighFruit':_weigh_fruit, 'DessertTower':_dessert_tower, 'WhiskTea':_whisk_tea,
    'OvenBread':_oven_bread, 'CrepeFlip':_flip_crepe, 'BagBun':_bag_bun,
    'ShakeDrink':_shake_soda, 'DinnerReveal':_cloche, 'CitrusPress':_citrus_press,
    'SoftServe':_soft_serve, 'DrainNoodles':_noodle_sieve, 'OpeningSign':_turn_sign,
    'CottonCandy':_cotton_candy, 'CakeRosettes':_pipe_cake, 'ScanSale':_scan_cereal,
}


def shop(action,seed,tempo):
    return _SHOP[action](seed,tempo)


MOVES={'shop':shop}
