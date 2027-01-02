"""Small articulated props assembled from the offline geometry primitives."""
from assembly import *
from am import align
def crate(w=.35,d=.29,h=.235,*,fill='citrus',side=.075,handles='shared',wood=OAK):
    # Local handles lie at half-width+32 mm. Place two grip pairs towards
    # the short ends so both actors can support the box at the same time.
    x,z=w*.5,d*.5
    parts=[box([0.,-.435*h,0.],[w,.038,d],BARK)]
    for k in range(3):
        u=(k-1)*h*.31
        for s in PAIR:
            parts+=[box([0.,u,s*(z-.007)],[w,.26*h,.014],wood),
                    box([s*(x-.007),u,0.],[.014,h*.27,d],SAND)]
    for s in PAIR:
        for sign in PAIR:
            parts.extend([box([s*(x-.016),0.,sign*(z-.016)],[.033,h,.033],BARK),
                          box([s*(x-.016),.422*h,sign*(z-.016)],[.037,.031,.037],GOLD)])
        if handles:
            for i in (PAIR if handles=='shared' else [0]):
                parts.append(rod([s*(x+.033),-h*.34,i*side],[s*(x+.033),h*.34,i*side],.015,PINE))
                for up in PAIR:
                    parts.append(rod([s*x,up*h*.327,i*side],[s*(x+.033),up*h*.327,i*side],.011,GOLD))
    if fill:
        n=max(3,int(w/.094))
        for i in range(n):
            for k in range(2):
                u=w*((i+.50)/n-.5);v=.236*d*(-1)**k
                r=min(w/n*.445,d*.218,.055)
                y=.36*h+.012*np.cos(2.31*i+1.42*k)
                dye=(SUN if (i+k)%3 else PEACH)if fill=='citrus'else (LIME if k else CLAY)
                parts.append(bead([u,y,v],r,dye,.947,18))
                parts.append(bead([u+.008,y+.936*r,v],r*.335,LEAF,.24,10,degrees(z=-24)))
    return parts
def chair():
    parts=[box([0.,.435,0.],[.425,.045,.42],OAK),box([0.,.463,0.],[.382,.025,.37],PINE)]
    for s in PAIR:
        for v in PAIR:
            parts.append(rod([s*.182,.009,v*.177],[s*.169,.43,v*.145],.02,BARK))
            parts.append(rod([s*.182,0.,v*.177],[s*.182,.036,v*.177],.021,GOLD))
        parts.append(rod([s*.168,.404,.161],[s*.168,.936,.209],.019,BARK))
        parts.append(rod([s*.177,.18,-.161],[s*.177,.18,.164],.014,OAK))
    for i in range(3):
        parts.append(block([0.,.782+.066*i,.197+.004*i],[.335,.055,.02],OAK,degrees(x=6)))
    parts.append(rod([-.206,.933,.207],[.206,.933,.207],.017,GOLD))
    return parts
def table(w=1.2,d=.56,y=.78,*,top=OAK):
    parts=[box([0,y-.029,0],[w,.058,d],top),box([0,y-.074,0],[w-.084,.04,d-.036],BARK)]
    for s in PAIR:
        for v in PAIR:
            p=[s*(w/2-.08),.5*(y-.068),v*(d/2-.069)]
            parts.append(box(p,[.051,y-.068,.051],PINE))
            parts.append(box([p[0],.041,p[2]],[.054,.046,.054],GOLD))
    return parts
def tiled(name,lo=-4.,hi=5.,width=6.,*,color=None):
    scene=flat_room(name,lo,hi,width)
    scene['blocks'][0]['rgb']=color or [.848,.853,.788]
    for z in np.arange(np.ceil(lo/.84)*.84,hi,.84):
        scene['blocks'].append(box([0.,.0004,z],[width,.0007,.004],[.761,.777,.728]))
    return scene
