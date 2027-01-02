"""Silent stage performances. All objects share the actor's performance clock."""
from art_active import *


def dance(action,seed,tempo):
    if action=='Waltz':
        s=Performer(5.96/tempo,seed,travel=dict(gait='walk',speed=.918,arm=.73,tempo=.94,angles=((0.,-20.),(5.96/tempo,88.))))
        u=s.u
        p=TAU*3.*u
        s.body(.026+.021*cos(p),.017*sin(p),.0,-2.-2.*sin(p),14.+6.*cos(p),5.*sin(p))
        for k,offset in ((-1,[-.391,.439,.249]),(1,[.151,.284,.396])):
            c=s.local(offset)+V(0,.024*sin(p-.4*k),0)
            s.hand(k,reach(s,k,c),mv(s.face,EY),mv(s.face,-k*EX),form='fruit',close=.42)
        s.eyes(s.local([-.512,.654,1.44]),.77)
        s.mark(Step=.14,Rise=.37,Turn=.72)
        return s.done()
    s=Performer(dict(Plie=4.31,Arabesque=5.58,Flamenco=4.92,Hula=5.33,Charleston=5.59)[action]/tempo,
           seed,.315 if action=='Plie'else .212,-.074 if action=='Arabesque'else -.023)
    u=s.u
    if action=='Plie':
        low=hold(u,.07,.33,.365,.658)
        high=hold(u,.3,.698,.757,.986)
        wide=s.C((0,.0),(.34,1.),(.69,.13),(.856,.85),(1.,.31))
        s.body(.013+.232*low,0.,.082*low,-2.+5.*low,5.*sin(TAU*u),0.)
        for k in PAIR:
            leg(s,k,V(0.,0.,0.),yaw=k*27.,knee_out=k*30.)
            open_arm(s,k,V(k*(.412*wide-.035),-.271+.317*wide+.661*high,.305-.176*wide-.135*high),
                     V(-k*(1.-wide),-.31-.63*wide,.14),V(-k*.28+.61*wide*k,.39*high-.31,.37))
        line_of_sight(s,12.*wide,1.4+.3*high)
        s.mark(Plié=.344,Port_de_bras=.686,Open=.864)
    elif action=='Arabesque':
        transfer=hold(u,.023,.244,.817,.993)
        rise=hold(u,.147,.478,.594,.911)
        s.body(.008+.018*transfer,-.116*transfer,-.031*rise,3.+33.*rise,-9.*rise,3.*rise)
        leg(s,1,V(.041*rise,.046*transfer+.264*rise,-.59*rise),47.*rise,12.*rise,4.*rise)
        open_arm(s,-1,V(.025-.099*transfer,-.35+.519*rise,.139+.279*transfer))
        open_arm(s,1,V(.092+.354*transfer,-.348+.378*rise,.102-.22*rise))
        line_of_sight(s,-19.*rise,1.39+.03*rise)
        s.mark(Transfer=.193,Extend=.493,Hold=.617,Recover=.868)
    elif action=='Flamenco':
        p=TAU*3.22*u
        strike=accents(u,.199,.347,.564,.661,.847,span=.023)
        lift=accents(u,.138,.282,.5,.607,.78,span=.031)
        sweep=hold(u,.062,.359,.554,.953)
        s.body(.02+.048*strike,-.073+.024*strike,.012,3.-8.*sweep,-25.*sin(TAU*u),-5.*sweep)
        leg(s,1,V(.009*lift,.113*lift,.051*lift),11.*lift)
        for k in PAIR:
            h=sweep if k<0 else 1.-sweep
            off=V(k*(.237+.058*cos(p)-.078*h),-.301+.714*h,.226+.044*k*sin(p))
            open_arm(s,k,off,V(-k,.25*cos(p),.21*sin(p)),V(k*.27*cos(p),.28*sin(p)+.24*h,.373))
        line_of_sight(s,-36.*sin(TAU*u-.29),1.36+.2*sweep)
        s.mark(Stamp=.199,Lift=.405,Double_stamp=.66,Flourish=.876)
    elif action=='Hula':
        p=TAU*3.84*u
        arc=sin(TAU*1.47*u-.51)
        s.body(.063+.027*cos(2.*p),.082*sin(p),.023*cos(p),3.+2.*cos(p),18.*arc,5.*sin(p))
        for k in PAIR:
            v=p-.46*k
            open_arm(s,k,V(.254*arc,-.108+.062*cos(v)+.054*k*arc,.31-.093*k*arc+.033*sin(v)),
                V(.07,-1.,.273*cos(v)),V(.642*arc,.331*sin(v),.614))
        line_of_sight(s,41.*arc)
        s.mark(Sway=.157,Ripple=.474,Reverse=.733)
    else:
        p=TAU*2.4*u
        swing=sin(p)
        s.body(.031+.041*cos(2*p)**2,.094*swing,.021,-1.+8.*cos(2*p),16.*swing,-6.*swing)
        for k in PAIR:
            step=wave(-k*swing,.035,.887)
            leg(s,k,V(-k*.074*step,.155*step,.37*step*sin(2.51*p+.8)),step*(18.-24.*sin(2.51*p+.8)),-k*19.*step)
            open_arm(s,k,V(k*(.179+.045*cos(p)),-.306-.059*k*cos(p),.121+.191*k*swing))
        line_of_sight(s,-9.*cos(p))
        s.mark(Kick=.107,Back_step=.324,Switch=.511)
    return s.done()


MOVES={'dance':dance}


def theatre(action,seed,tempo):
    baton=action=='Baton'
    s=Performer((5.31 if baton else 4.98)/tempo,seed,.234,-.047,
           travel=dict(gait='walk',speed=1.05,tempo=1.12,arm=1.124)if baton else None)
    u=s.u
    if action=='Robot':
        # Independent starts and stops at the knee, ribcage, then wrists.
        hit=hold(u,.044,.155,.246,.376)+hold(u,.536,.666,.781,.941)
        turn=hold(u,.12,.26,.29,.493)-hold(u,.51,.642,.817,.972)
        s.body(.023+.104*hit,.053*turn,.046*hit,3.+9.*hit,27.*turn,-7.*turn)
        for k in PAIR:
            a=hold(u,.016,.155,.244,.372) if k<0 else hold(u,.245,.379,.542,.683)
            b=hold(u,.649,.759,.846,.979)
            open_arm(s,k,V(k*(.121+.181*b),-.238+.427*a+.226*b,.288+.051*a-.143*b),
                     V(-.82*k,-.31,.11),V(.25*k*b,-1.+2.14*a,.31))
        line_of_sight(s,41.*turn,1.25+.18*hit)
        s.mark(Wind=.092,Freeze=.211,Reverse=.594,Lock=.799)
    elif action=='Wave':
        p=TAU*1.72*u-.73
        s.body(.024+.021*cos(p),.042*sin(p),.023,4.+4.*sin(p+.35),4.*sin(p),6.*cos(p))
        for k in PAIR:
            hand=sin(p-1.72*k)
            elbow=sin(p-.89*k)
            open_arm(s,k,V(k*(.394+.036*hand),.152*hand,.113+.028*elbow),-EY,
                V(.65*k,.58*cos(p-1.72*k),.063),V(.091*k,.68*elbow,-.77))
        line_of_sight(s,44.*sin(p-.49))
        s.mark(Left_wrist=.097,Chest=.278,Right_wrist=.397,Return=.796)
    elif action=='Tap':
        cycle=TAU*2.09*u
        s.body(.036+.023*sin(4*cycle),.078*sin(cycle),.017,6.+6.*sin(2*cycle),-9.*cos(cycle),2.*sin(cycle))
        for k in PAIR:
            tap=wave(-k*sin(cycle),.0,.794)
            a=sin(2*cycle-1.)
            q=tap*(23.*a+7.)
            leg(s,k,V(k*.047*tap,tap*(.058+.013*cos(4*cycle))+.056*np.maximum(q,0.)*RAD,
                      (.193-.111*a)*tap),q,8.*k*tap)
            s.hand(k,s.local(V(k*.181,.042+.017*sin(cycle),.084)),EY,form='fruit',close=.45)
        s.eyes([.05,.448,1.07],.451)
        s.mark(Toe=.083,Heel=.19,Change_feet=.253)
    elif action=='Conduct':
        p=TAU*3.29*u
        cue=hold(u,.131,.341,.584,.78)
        stop=wave(u,.754,.922)
        down=(1.-stop)*cos(2.*p)
        arc=sin(p)*(1.-stop)
        s.body(.024+.017*down,.043*arc,0.,4.+4.*down,-12.*cue+7.*arc,-4.*cue)
        c=shoulder(s,1)+V(.053+.184*arc+.134*stop,.021-.124*down+.127*stop,.346+.038*sin(2.*p))
        s.tool(1,'Baton',[rod([0,-.049,0],[0,.065,0],.012,BARK),rod([0,.065,0],[0,.384,0],.005,MILK)],
            c,degrees(52.+29.*down,-7.,19.-26.*arc),normal=-EX,r=.019)
        open_arm(s,-1,V(-.093-.158*cue,-.262+.329*cue+.26*stop,.238+.104*cue),V(.7,.29,.81),V(-.22,.42,.83))
        line_of_sight(s,-28.*cue+13.*arc)
        s.mark(Pickup=.109,Cue=.352,Cut_off=.891)
    elif baton:
        p=TAU*2.227*u
        a=hold(u,.126,.382,.653,.897)
        s.body(lean=-1.,twist=3.*sin(p))
        c=s.local(V(.24+.071*sin(p),.23+.247*a+.058*cos(2.*p),.234+.059*cos(p)))
        rot=s.face@degrees(26.+41.*cos(p)*a,0.,-20.+21.*sin(p))
        s.tool(1,'Mace',[rod([0,-.38,0],[0,.448,0],.018,OAK),bead([0,.454,0],.061,GOLD,1.42),
               disk([0,.375,0],EY,.041,.042,RED),bead([0,-.387,0],.029,CREAM)],c,rot,normal=mv(s.face,-EX))
        s.eyes(s.local([.17,.616,2.98]))
        s.mark(March=.154,Present=.429,Recover=.827)
    else:
        crossfoot=hold(u,.036,.315,.76,.981)
        bend=hold(u,.249,.49,.563,.828)
        lift=accents(u,.178,.873,span=.075)
        s.body(.017+.212*bend,-.081*crossfoot,.069*bend,5.+22.*bend,12.*crossfoot,3.*bend)
        leg(s,1,V(-.205*crossfoot,.093*lift+.058*crossfoot,-.26*crossfoot),23.*crossfoot,-7.*crossfoot)
        for k in PAIR:
            open_arm(s,k,V(k*(.046+.243*crossfoot),-.388+.17*crossfoot,.094+.051*bend),V(-k,-.15,.064))
        s.eyes(V(-.24*crossfoot,1.423-1.52*bend,1.6+s.zeros))
        s.mark(Step_back=.229,Curtsy=.503,Rise=.749)
    return s.done()


MOVES['theatre']=theatre


def _trail(s,tip,k,count,tone,spiral=False):
    # Follow the moving tip at successive delays. The free end hangs when still.
    end=tip
    for i in range(1,count+1):
        delay=i*(.049 if spiral else .052)
        j=np.maximum(np.arange(s.n)-round(HZ*delay),0)
        p=tip[j]+V(k*.025*i,-.037*i-.0007*i*i,.017*i)
        s.rope('Silk %d %02d'%(k,i),end,p,.016 if spiral else .023,tone if i<count-1 else GOLD)
        end=p


def pageant(action,seed,tempo):
    s=Performer((5.952 if action=='Banner' else 5.26)/tempo,seed,.312,-.16,
           travel=dict(gait='walk',speed=.91,tempo=.94,angles=((0.,-18.),(5.26/tempo,25.)))if action=='Lantern' else None)
    u=s.u
    p=TAU*u
    if action=='Fan':
        veil=hold(u,.073,.342,.503,.774)
        show=hold(u,.432,.788,.849,.986)
        s.body(.024+.105*veil,.048*show-.055*veil,.03*veil,7.*veil-6.*show,-22.*veil+23.*show,5.*veil)
        c=V(.23-.243*veil+.224*show,1.067+.073*veil+.31*show,.207+.134*veil+.021*show)
        pieces=[rod([0,-.061,0],[0,.086,0],.014,OAK),bead([0,.046,0],.021,GOLD)]
        for i,ang in enumerate(np.linspace(-.927,.927,15)):
            a=xyz(0.,0.,ang)
            pieces.extend([rod([0,.04,0],.04*EY+mv(a,[0,.269,0]),.004,BARK),
                block(.04*EY+mv(a,[0,.18,.006]),[.037,.151,.008],PEACH if i%2 else RED,a),
                block(.04*EY+mv(a,[0,.252,.011]),[.037,.013,.006],GOLD,a)])
        s.tool(1,'Fan',pieces,c,degrees(13.-14.*veil,-17.+18.*veil,-26.+21.*veil-17.*show))
        open_arm(s,-1,V(-.102-.297*show,-.289+.328*show,.179+.125*veil))
        line_of_sight(s,-27.*veil+8.*show,1.28+.32*show)
        s.mark(Veil=.327,Pause=.448,Reveal=.751)
    elif action=='Banner':
        a=sin(p*1.617-.74)
        beat=sin(p*3.234-.81)
        s.body(.066+.049*beat,.087*a,.043,3.-6.*beat,23.*a,-6.*a)
        c=V(.076+.149*a,1.069-.068*beat,.311-.039*beat)
        r=degrees(12.+6.*beat,0.,-13.-41.*a)
        ob=s.two('Flagstaff',[rod([0,-.365,0],[0,.748,0],.019,BARK),bead([0,.753,0],.038,GOLD)],
                 c,r,[[0,-.156,0],[0,.16,0]],axis=EY,normal=None)
        top=ob.point([0,.718,0])
        for i in range(6):
            spin=ry(.41*sin(p*2.7-i*.48)+.25*cos(p*1.617-.74))
            basis=r@spin
            advance=mv(basis,EX)*.089
            pieces=[box([0,-.208,0],[.092,.414,.014],RED if i<5 else GOLD),
                box([0,-.065,.008],[.092,.027,.005],CREAM),box([0,-.357,.008],[.092,.018,.005],GOLD)]
            s.prop('Flag panel %d'%i,pieces,top+.5*advance,basis)
            top=top+advance
        line_of_sight(s,32.*a,1.77)
        s.mark(Dip=.166,Sweep=.417,Reverse=.719)
    elif action=='Ribbon':
        a=TAU*5.481*u
        wide=sin(1.221*p)
        s.body(.067+.053*wide,.066*wide,.034,11.+8.*wide,15.*wide,-6.*wide)
        c=shoulder(s,1)+V(.15+.108*cos(a)+.074*wide,.048+.122*sin(a),.282+.014*cos(a))
        r=degrees(67.-23.*sin(a),21.+22.*cos(a),-14.)
        ob=s.tool(1,'Ribbon wand',[rod([0,-.084,0],[0,.311,0],.011,CREAM)],c,r,normal=-EX)
        _trail(s,ob.point([0,.313,0]),1,17,PEACH,True)
        open_arm(s,-1,V(-.316-.057*wide,-.07-.21*wide,.087-.164*wide))
        s.eyes(follow(ob.point([0,.223,.43]),.191),.623)
        s.mark(Circle=.147,Spiral=.402,Finish=.879)
    elif action=='Parasol':
        turn=sin(p-.71)
        up=hold(u,.097,.42,.616,.959)
        s.body(.041-.027*up,.058*turn,.018,2.-7.*up,28.*turn,4.*turn)
        c=V(.222+.092*turn,1.123+.128*up,.198+.037*turn)
        r=degrees(-29.+19.*up,0.,-12.+7.*turn)
        ob=s.tool(1,'Parasol',[rod([0,-.132,0],[0,.676,0],.014,OAK),bead([0,.685,0],.026,GOLD)],c,r)
        cover=[turn_part([0,0,0],[[-.162,.444],[-.151,.446],[-.038,.17],[0.,.022]],RED,ID,24)]
        for a in np.arange(12)*PI/6:
            tip=V(.444*sin(a),-.162,.444*cos(a))
            cover.extend([rod([0,0,0],tip,.005,CREAM),bead(tip,.011,GOLD)])
        s.prop('Canopy',cover,ob.point([0,.663,0]),r@ry(p*1.53))
        open_arm(s,-1,V(-.117-.186*up,-.349+.344*up,.111+.158*up))
        line_of_sight(s,41.*turn,1.41+.25*up)
        s.mark(Raise=.26,Twirl=.66,Rest=.915)
    elif action=='Silk':
        cross_over=cos(p*1.76)
        sky=sin(p*1.76)
        s.body(.071-.052*sky,.064*sin(p),.032,8.-9.*sky,14.*sin(p),-11.*cos(p))
        for k in PAIR:
            c=shoulder(s,k)+V(k*(.079+.306*cross_over),.048+.266*sky+.086*k,.232-.119*cross_over+.057*k)
            q=s.hand(k,reach(s,k,c),EY,-EX*k,form='fruit',close=.71)
            _trail(s,q,k,10,JADE if k<0 else RED)
        line_of_sight(s,36.*sin(p),1.53+.28*sky)
        s.mark(Cross=.265,Spread=.561,Fold=.829)
    else:
        p=TAU*3.994*u
        lift=hold(u,.226,.508,.631,.9)
        for k in PAIR:
            c=s.local(V(k*(.311+.104*lift),.119+.28*lift+k*.037*cos(p),.229-.144*k*sin(p)))
            swing=s.face@degrees(k*23.*sin(p-.67),0.,-8.*k)
            parts=[loop([0,-.068,0],EZ,.065,.009,.012,BARK),
                   bead([0,-.241,0],.094,RED,1.277),disk([0,-.135,0],EY,.067,.031,GOLD),
                   disk([0,-.346,0],EY,.058,.029,GOLD),rod([0,-.347,0],[0,-.437,0],.014,CREAM)]
            for h in [-.049,0.,.049]:
                parts.append(loop([0.,-.241+h,0.],EY,.096-.15*abs(h),.008,.008,GOLD))
            s.tool(k,'Lantern '+str(k),parts,c,swing,axis=EX,normal=-EY)
        s.eyes(s.local([.31,.62,1.74]))
        s.mark(Procession=.1,Raise=.476,Lower=.796)
    return s.done()


MOVES['pageant']=pageant


def percussion(action,seed,tempo):
    s=Performer(4.77/tempo,seed,.315,-.109,env=dict(blocks=[],objects=[]))
    u=s.u
    if action=='Gong':
        strike=hold(u,.321,.488,.493,.802)
        wind=hold(u,.027,.249,.305,.529)
        s.body(.035+.043*strike,.025-.055*strike,.031*wind,6.+9.*strike-5.*wind,21.*wind-21.*strike,2.*wind)
        s.static([rod([-.541,1.89,.707],[.54,1.89,.707],.037,OAK)])
        for k in PAIR:
            s.static([rod([.482*k,0,.707],[.482*k,1.875,.707],.035,BARK),
                    rod([.181*k,1.884,.707],[.181*k,1.444,.707],.009,RED)])
        t=np.maximum(s.t-.489*s.d,0.)
        swing=.063*np.exp(-t*1.2)*sin(t*10.)
        s.prop('Gong',[disk([0,0,0],EZ,.342,.028,GOLD),loop([0,0,0],EZ,.345,.019,.072,BARK),
                bead([0,0,-.017],.076,OAK,1.),loop([0,0,-.013],EZ,.154,.009,.018,PLUM)],V(0,1.224,.71+swing),degrees(8.*swing))
        c=V(.236+.152*wind-.143*strike,1.069+.302*wind+.085*strike,.263-.093*wind+.073*strike)
        r=degrees(41.-34.*wind+35.*strike,-16.,5.)
        s.tool(1,'Beater',[rod([0,-.115,0],[0,.247,0],.016,OAK),bead([0,.238,0],.052,RED)],c,r,solver='offset',mode='power',pole=V(.45,-.92,-.69))
        open_arm(s,-1,V(-.108-.161*strike,-.221+.193*wind,.183-.124*strike))
        s.eyes([0.,1.25,.656])
        s.mark(Prepare=.253,Impact=.489,Rebound=.591)
    elif action=='Cymbals':
        clash=accents(u,.259,.702,span=.093)
        high=hold(u,.302,.563,.739,.975)
        s.body(.027+.071*clash,.039*sin(TAU*u),.018,3.+9.*clash,8.*sin(TAU*u),-4.*high)
        for k in PAIR:
            c=V(k*(.361-.292*clash),1.128+.242*high+.078*k*(1.-clash),.271+.094*clash)
            r=degrees(0.,k*22.*(1.-clash),k*15.*(1.-clash))
            s.tool(k,'Cymbal '+str(k),[disk([-.067*k,0,0],EX,.164,.008,GOLD),
                disk([-.053*k,0,0],EX,.066,.031,OAK),rod([0,-.052,0],[0,.052,0],.016,BARK)],c,r)
        line_of_sight(s,3.,1.39+.09*high)
        s.mark(Strike=.259,Lift=.481,Clash=.702)
    elif action=='Mallets':
        p=TAU*4.33*u
        side=sin(TAU*u-.935)
        s.body(.032+.012*cos(2.*p),.099*side,.012,11.+4.*cos(p),11.*side,-4.*side)
        s.static([box([0,.826,.476],[.901,.069,.219],BARK)])
        for k in PAIR:s.static([box([k*.362,.399,.476],[.041,.798,.201],OAK)])
        for i in range(13):
            s.static([box([-.408+.068*i,.881,.499],[.061,.041,.308-.009*i],OAK if i%2 else GOLD)])
        for k in PAIR:
            h=.5+.5*k*sin(p)
            c=V(.184*side+k*.115,.967+.113*h,.34-.019*h)
            s.tool(k,'Mallet '+str(k),[rod([0,-.065,0],[0,.167,0],.008,STEEL),bead([0,.176,0],.022,RED)],
                   c,degrees(104.-29.*h,-6.*k),solver='offset',mode='auto',normal=V(-k,-.64,-.24),pole=V(.84*k,-.55,-.54))
        s.eyes(V(.31*side,.922+s.zeros,.512+s.zeros))
        s.mark(Start=.052,Across=.39,Return=.78)
    else:raise ValueError('Unsupported instrument')
    return s.done()

MOVES['percussion']=percussion


def instrument(action,seed,tempo):
    s=Performer(5.26/tempo,seed,.239,-.071,seat=action=='Keys')
    u=s.u
    p=TAU*u
    if action=='Fiddle':
        bow=sin(2.741*p-.91)
        angle=-36.+6.*sin(p)
        s.body(.016+.012*cos(2.*p),-.038*bow,0.,-1.+5.*cos(p),-9.-6.*bow,6.+4.*bow)
        rot=degrees(-4.+6.*cos(2.*p),angle,5.)
        c=s.a.at(5)+V(-.071,-.139,.096)
        v=s.prop('Violin',[disk([0,0,.042],EY,.079,.049,BARK),disk([0,0,.149],EY,.066,.043,OAK),
                box([0,.024,.229],[.032,.022,.334],INK),box([0,.041,.114],[.055,.024,.007],SAND),
                bead([0,.019,.413],.029,BARK)]+[rod([i*.009,.055,.04],[i*.009,.037,.387],.0017,CREAM) for i in range(-1,3)],c,rot)
        left=v.point(V(.0,.014,.321+.037*cos(p*1.7)))
        s.hand(-1,left,v.direction(EZ),EY,close=.84+.089*sin(7.*p))
        r=rot@degrees(0.,0.,78.+11.*cos(p*2.))
        toe=v.point([0,.06,.121])
        grip=toe-mv(r,EY)*(.269+.122*bow)[:,None]
        s.tool(1,'Bow',[rod([0,-.048,0],[0,.561,0],.006,BARK),rod([-.015,.005,0],[-.015,.561,0],.003,CREAM),
              rod([0,.56,0],[-.015,.56,0],.004,BARK)],grip,r,normal=-EY)
        s.eyes(left+.42*EZ,.644)
        s.mark(Set_bow=.057,Draw=.236,Return=.41)
    elif action=='Accordion':
        stretch=.5-.5*cos(p*2.21)
        s.body(.024+.017*stretch,-.059*stretch,0.,2.+6.*cos(p*1.4),6.-16.*stretch,4.*sin(p))
        z=1.112+.043*sin(p*1.4)
        width=.127+.187*stretch
        center=V(-.071*stretch,z,.207+.022*cos(p))
        for k in PAIR:
            c=center+V(k*(width*.5+.049),.0,.0)
            parts=[box([0,0,0],[.104,.294,.151],PLUM),
                   box([k*.047,0,0],[.017,.31,.164],BARK)]
            for j in range(-5,6):
                if k>0:
                    parts.append(box([0,j*.024,.083],[.081,.022,.013],MILK))
                    if j%3:parts.append(box([-.018,j*.024-.011,.094],[.041,.009,.013],INK))
                else:parts.append(bead([0,j*.023,.077],.008,CREAM))
            s.prop('Cabinet '+str(k),parts,c)
            target=c+V(.034*k,.059*k*sin(3.*p),.094 if k==1 else .056)
            s.hand(k,target,EY,-k*EX,form='fruit',close=.61+.15*sin(6.*p))
        folds=[box([0,0,0],[1.,.231,.121],INK)]+[box([i/14,0,0],[.031,.25,.139],OAK)for i in range(-6,7)]
        s.prop('Bellows',folds,center)
        s.stage.scene['objects'][-1]['paper']=width.tolist()
        line_of_sight(s,-14.*stretch,1.34+.14*sin(p))
        s.mark(Expand=.231,Fold=.444,Expand_again=.677)
    elif action=='Slide':
        extension=s.C((0,.13),(.178,.976),(.29,.321),(.389,.683),(.534,.103),(.772,1.),(.911,.243),(1.,.27))
        high=hold(u,.512,.779,.851,1.)
        s.body(.027-.018*high,.028*sin(p),0.,7.-13.*high,-8.*extension,3.*sin(p))
        line_of_sight(s,-6.,1.248+.556*high)
        mouth=s.a.at(5)+mv(s.a.r[5],[0,-.026,.097])
        r=degrees(7.-18.*high,-6.)
        tubing=[rod([0,0,0],[0,0,.342],.009,GOLD),rod([0,-.062,.047],[0,-.062,.32],.011,GOLD),
            rod([-.057,.056,-.16],[-.057,.056,.445],.018,GOLD),
            rod([-.057,.056,-.16],[0,-.062,.047],.012,OAK),rod([-.057,.056,.124],[0.,-.062,.124],.012,GOLD),
            turn_part([-.057,.056,.444],[[0,.019],[.055,.036],[.094,.098],[.102,.101],[.097,.086],[.079,.054]],
                      GOLD,degrees(90.))]
        horn=s.prop('Trombone',tubing,mouth,r)
        s.hand(-1,horn.point([-.036,-.022,.124]),horn.direction(EY),EX,solver='offset')
        q=horn.point(V(.0,-.031,.142+.185*extension))
        s.prop('Slide',[rod([0,-.031,0],[0,.031,0],.013,GOLD),
                   rod([0,-.031,.277],[0,.031,.277],.013,GOLD)]+
                   [rod([0,k*.031,0],[0,k*.031,.277],.011,STEEL) for k in PAIR],q,r)
        s.hand(1,q,horn.direction(EY),-EX)
        s.mark(Extend=.178,Withdraw=.534,Bell_up=.773)
    elif action=='Harp':
        side=sin(p*1.52)
        s.body(.019+.019*side,.041*side,0.,6.+4.*sin(2.*p),9.*side,-4.*side)
        s.static([box([0,.045,.372],[.731,.089,.253],BARK),rod([-.312,.067,.36],[-.312,1.369,.36],.033,GOLD),
               rod([-.312,1.369,.36],[.319,1.229,.36],.052,OAK),
               rod([-.312,.106,.36],[.319,1.229,.36],.053,BARK)])
        for j in range(15):
            x=-.267+j*.035
            s.static([rod([x,.179+j*.062,.36],[x,1.365-j*.008,.36],.0025,GOLD if j%4 else CLAY)])
        for k in PAIR:
            v=TAU*(4.7+k*.61)*u
            q=V(.067*k+.094*sin(1.96*p+.78*k),1.085+.087*k+.145*cos(p*1.57+k),.302+.046*sin(v))
            s.hand(k,q,EY,-k*EX,form='fruit',close=.45+.274*cos(v))
        s.eyes(V(.111*side,1.04+s.zeros,.54+s.zeros),.713)
        s.mark(Pluck=.118,Sweep=.404,Separate=.836)
    elif action=='Keys':
        base=np.mean(s.a.root,axis=0)
        side=sin(1.24*p-1.37)
        s.body(lean=8.+6.*sin(1.91*p),twist=13.*side,roll=-7.*side)
        z=base[2]+.463
        s.static([box([0,.676,z],[1.129,.081,.192],INK),box([0,.686,z+.122],[1.129,.129,.098],BARK)])
        for k in PAIR:s.static([box([k*.499,.332,z],[.061,.664,.178],BARK)])
        for i in range(29):
            x=(i-14)*.038
            s.static([box([x,.719,z-.027],[.036,.026,.151],MILK)])
            if i%7 not in (2,6):s.static([box([x+.017,.739,z+.006],[.021,.023,.089],INK)])
        for k in PAIR:
            ph=TAU*(5.414+1.83*k)*u
            q=V(.247*side+k*(.114+.037*sin(ph*.372)),.75+.021*cos(ph),z-.067+.029*sin(ph*.613))
            s.palm(k,q,EZ,-EY)
        s.eyes(V(.321*side,.76+s.zeros,z+s.zeros))
        s.mark(Low=.066,Across=.413,Return=.806)
    else:
        p=TAU*u
        beat=sin(p*5.052)
        s.body(.026+.014*beat,.041*sin(p*1.33),0.,5.+4.*cos(p*2.26),13.*sin(p*1.33),2.*sin(3.*p))
        c=V(.114+.041*sin(p*1.33),1.055+.024*cos(p*2.26),.204+.025*sin(p))
        rot=degrees(0.,7.*sin(p*1.33),-17.+9.*cos(p))
        body=[disk([.066,0,0],EZ,.116,.071,OAK),disk([-.066,0,0],EZ,.09,.066,OAK),
              disk([-.036,0,.036],EZ,.039,.009,INK),box([-.267,0,.014],[.325,.05,.029],BARK),
              box([-.443,0,.007],[.074,.068,.039],OAK),box([.108,0,.044],[.017,.076,.016],INK)]
        for j in range(-1,3):body.append(rod([-.421,j*.009,.034],[.108,j*.009,.052],.0019,MILK))
        lute=s.prop('Ukulele',body,c,rot)
        s.hand(-1,lute.point(V(-.33+.047*sin(1.79*p),0,0)),lute.direction(EX),EY,mode='swivel',close=.72+.116*cos(3.*p))
        s.hand(1,lute.point(V(.021+.033*cos(5.052*p),.083*beat,.083)),EY,-EZ,form='fruit',close=.563)
        s.eyes(lute.point([-.24,.09,.461]),.443)
        s.mark(Strum=.158,Shift=.462,Upstroke=.822)
    return s.done()


MOVES['instrument']=instrument


def circus(action,seed,tempo):
    s=Performer((5.38 if action!='Diabolo'else 4.71)/tempo,seed,.264,-.104)
    u=s.u
    p=TAU*u
    if action=='Cascade':
        # A single hand catches every other beat. Each ball visits both
        # hands in six beats. Use shared catch points for the ballistic arcs.
        period=.27/tempo
        beat=s.t/period
        airtime=2.37
        def palm_path(k,t):
            v=PI*t
            return V(k*(.178-.065*cos(v-.34)),1.084+.073*sin(v),.31-.035*cos(v+.2))
        s.body(.033+.016*cos(PI*beat),.031*sin(PI*beat),0.,1.+2.*cos(p),4.*sin(PI*beat),2.*cos(PI*beat))
        for k in PAIR:
            t=beat-(1 if k>0 else 0)
            s.palm(k,palm_path(k,t),EZ,EY,pole=V(k*.49,-1.,-.54))
        for ball,tone in enumerate((GOLD,JADE,RED)):
            launch=ball+3.*np.floor((beat-ball)/3.)
            tau=beat-launch
            k=2.*(launch%2.)-1.
            v=np.minimum(1.,tau/airtime)
            flight=s.mix(palm_path(k,0.),palm_path(-k,airtime-1.),v)
            flight+=V(0.,4.905*(period*airtime)**2*v*(1.-v),.038*sin(PI*v))
            c=np.where((tau<airtime)[:,None],flight,palm_path(-k,tau-1.))
            s.prop('Ball '+str(ball),[bead([0,0,0],.041,tone)],c+.04*EY)
        s.eyes(V(.054*sin(PI*beat),1.484+s.zeros,.49+s.zeros),.773)
        s.mark(Throw=.1,Catch=.271,Cascade=.553)
    elif action=='Plate':
        high=hold(u,.192,.523,.691,.938)
        v=5.127*p
        s.body(.039-.036*high,.047*high,.013,5.-11.*high,11.*sin(p),4.*high)
        grip=V(.257+.04*sin(v)+.088*high,1.095+.329*high,.24+.052*cos(v))
        r=degrees(4.+6.*cos(v),0.,-3.+6.*sin(v))
        pin=s.tool(1,'Spindle',[rod([0,-.074,0],[0,.439,0],.009,OAK)],grip,r)
        tip=pin.point([0,.439,0])
        plate=[turn_part([0,0,0],[[0,.0],[.012,.093],[.045,.162],[.055,.161],[.024,.094],[.017,.0]],JADE),
               loop([0,.053,0],EY,.163,.011,.008,CREAM),bead([.119,.032,0],.012,GOLD)]
        s.prop('Plate',plate,tip,degrees(6.*sin(v),0.,7.*cos(v))@ry(p*9.66))
        open_arm(s,-1,V(-.149-.219*high,-.245+.313*high,.173-.115*high))
        s.eyes(tip,.821)
        s.mark(Center=.129,Raise=.434,Steady=.676)
    elif action=='Hoop':
        q=5.647*p
        high=sin(p*1.571)
        s.body(.046+.017*sin(q),.073*cos(q),.056*sin(q),6.+5.*sin(q),9.*cos(q),7.*cos(q))
        for k in PAIR:
            open_arm(s,k,V(.159*k+.047*sin(q),.099+.193*k*high,.214+.068*k*cos(q)))
        c=s.a.root+V(.226*cos(q-.56),.046+.013*cos(2.*q),.226*sin(q-.56))
        s.prop('Hoop',[loop([0,0,0],EY,.356,.022,.024,JADE,n=44),
                  bead([.344,0,0],.024,PEACH),bead([-.344,0,0],.024,GOLD)],
               c,degrees(8.*cos(q),0.,8.*sin(q))@ry(-q))
        line_of_sight(s,15.*high)
        s.mark(Rotate=.125,Hips=.468,Arms_up=.795)
    elif action=='TopHat':
        reach_in=hold(u,.119,.351,.446,.71)
        reveal=wave(u,.461,.759)
        s.body(.027+.066*reach_in,-.052*reach_in+.034*reveal,.022,6.+13.*reach_in-9.*reveal,-12.*reach_in+14.*reveal,4.*reach_in)
        center=V(-.117+.038*reach_in-.125*reveal,.96-.083*reach_in+.094*reveal,.304+.027*reach_in)
        hat=s.tool(-1,'Hat',[turn_part([0,0,0],[[-.078,0.],[-.078,.111],[.087,.12],[.087,.109],[-.064,.097],[-.064,0.]],INK),
            loop([0,.089,0],EY,.166,.058,.012,INK),loop([0,.056,0],EY,.121,.014,.033,RED)],
            center,grip=[-.101,.011,0.],form='fruit',close=.76)
        q=s.mix(V(.248+.113*reveal,1.225+.147*reveal,.232+.084*reveal),hat.center+.051*EY,reach_in)
        q[:,1]+=.174*pulse(u,.564,.086)
        stems=[rod([0,-.074,0],[0,.117,0],.017,LEAF)]
        for j in range(7):
            angle=TAU*j/7.
            tip=V(.067*cos(angle),.154+.028*sin(2.*angle),.067*sin(angle))
            stems.extend([rod([0,.042,0],tip,.005,LEAF),bead(tip,.036,[RED,PEACH,GOLD][j%3])])
        s.tool(1,'Bouquet',stems,q,degrees(12.*reveal,0.,-34.*reveal),close=.273+.68*wave(u,.28,.439))
        s.stage.scene['objects'][-1]['in']=.459*s.d
        s.eyes(s.mix(center,q+.136*EY,wave(u,.402,.634)),.738)
        s.mark(Reach=.231,Conceal=.418,Reveal=.663,Present=.871)
    elif action=='Puppet':
        v=p*2.608
        a=sin(v)
        s.body(.026+.019*cos(v),.071*sin(p),0.,9.+8.*cos(p),16.*sin(p),6.*a)
        c=V(.201*sin(p),.653+.062*cos(v*2.),.488+.053*cos(p))
        r=degrees(9.*cos(p),27.*sin(p),13.*a)
        toy=s.prop('Marionette',[box([0,0,0],[.105,.143,.081],JADE),bead([0,.121,0],.058,SAND),
            disk([0,.168,0],EY,.076,.014,PLUM),disk([0,.192,0],EY,.048,.049,RED)]+
            [bead([k*.024,.127,.054],.009,INK)for k in PAIR],c,r)
        for k in PAIR:
            q=V(k*.153+.151*sin(p),1.281+.124*k*a,.38+.052*k*cos(v))
            grip=s.tool(k,'Control '+str(k),[rod([0,-.068,-.105],[0,-.068,.156],.01,OAK),
                rod([0,-.068,0],[0,.052,0],.013,BARK)],q,degrees(19.*cos(v),0.,0.))
            arm=toy.point([k*.051,.051,0])
            leg_top=toy.point([k*.034,-.063,0])
            hand=arm+V(k*.092,.122*k*a,.046)
            shoe=leg_top+V(k*.039,-.167+.069*k*cos(v),.092*k*cos(v))
            for label,start,end,anchor in [('Arm',arm,hand,.152),('Leg',leg_top,shoe,-.082)]:
                s.rope(label+str(k),start,end,.019,OAK)
                s.rope('String '+label+str(k),grip.point([0,-.068,anchor]),end,.0026,STEEL)
                s.prop('End '+label+str(k),[bead([0,0,0],.026,RED if label=='Leg'else SAND)],end)
        s.eyes(c,.74)
        s.mark(Pull=.179,Step=.373,Bow=.783)
    else:
        rise=hold(u,.309,.536,.651,.874)
        v=p*3.72
        whip=sin(v)*(1.-rise)
        lift=hold(u,.387,.505,.652,.811)
        s.body(.116-.105*rise,.058*whip,.043-.024*rise,14.-17.*rise,11.*whip,4.*whip)
        tips=[]
        for k in PAIR:
            c=V(k*(.201+.158*rise),1.015+.247*lift+.079*k*whip,.33+.023*cos(v))
            ob=s.tool(k,'Stick '+str(k),[rod([0,-.057,0],[0,.228,0],.011,OAK)],c,degrees(73.-16.*lift,-k*3.),normal=V(-k,-.64,-.24),solver='offset',mode='power',pole=V(.53*k,-.84,-.55))
            tips.append(ob.point([0,.228,0]))
        mid=.5*(tips[0]+tips[1])+V(.084*whip,-.276+.229*rise,.0)
        for i,tip in enumerate(tips):s.rope('String '+str(i),tip,mid,.0035,BARK)
        c=mid.copy()
        out,back=np.searchsorted(u,[.506,.652])
        t=s.t[out:back]-s.t[out];dt=s.t[back]-s.t[out]
        c[out:back]=mid[out]+(t/dt)[:,None]*(mid[back]-mid[out])+V(0.,4.905*t*(dt-t),0.)
        prop=[turn_part([0,0,0],[[-.088,.089],[-.046,.069],[0,.013],[.046,.069],[.088,.089]],JADE,degrees(90.)),
              rod([0,0,-.067],[0,0,.067],.012,GOLD)]
        s.prop('Diabolo',prop,c,xyz(0.,0.,p*12.))
        s.eyes(c+.181*EZ,.904)
        s.mark(Spin=.248,Toss=.506,Catch=.652,Absorb=.799)
    return s.done()


MOVES['circus']=circus
