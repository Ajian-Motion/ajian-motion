"""Continuous spade to a common container. Lengths in metres, local reference frame."""
from dataclasses import replace
from kin12 import *
import earth12 as E
from objects12 import (box, cylinder, round_shape,turn_part,object_motion,place_parts,
                       flat_room, GREEN, DEEP, GOLD, WOOD, BROWN)
from bench_scene12 import tube

def container(center,r,h):
    # The rim, the hollow inside and an existing soil bed share one origin.
    rim=[.81,.55,.313];buff=[.659,.394,.222]
    rings=[[0,0],[0,r*.77],[.045,r*.815],[h*.92,r],[h*.97,r+.006,rim],
           [h,r+.002],[h,r-.018],[h-.022,r-.022,buff],[.04,.74*r],[.04,0.]]
    parts=[turn_part([0,0,0],rings,[.756,.5,.299],detail=40),
           cylinder([0,h*.277,0],.812*r,h*.428,[.358,.213,.138],n=40)]
    for f in (.116,.271,.45,.64,.80,.921):
        off=r*(.793+.235*f)
        parts.append(turn_part([0,h*f,0],[[-.008,off-.003],[-.003,off+.006],[.006,off+.008],[.009,off-.004]],DEEP if f in (.116,.921)else rim,detail=40))
    for s in (-1,1):
        for v in (-.056,.056):
            parts.append(tube([s*(r-.022),h-.037,v],[s*(r+.047),h-.019,v],.011,DEEP))
        parts.append(tube([s*(r+.047),h-.019,-.069],[s*(r+.047),h-.019,.069],.014,GOLD))
    return place_parts(center,ID,parts)
def make_soil(spec,debug=False):
    cfg=dict(spec)
    width=cfg.pop('basket_radius',.284);rim=cfg.pop('basket_height',.38)
    shift=cfg.pop('basket_offset',0.);advance=cfg.pop('lead',.124)
    step_flow=cfg.pop('step_flow',0.)
    if not 0.<=step_flow<=1.:raise ValueError('step_flow ranges from 0 to 1')
    p=E.Earthwork(**cfg)
    if not(16<=p.throw<=60 and p.kind=='dig' and .244<=width<=.345 and .27<=rim<=.44 and abs(shift)<=.14 and 0<=advance<=.24):
        raise ValueError('Outside soil-transfer limits')
    # Check the unchanged stroke inputs with the old mechanical constraints;
    # throw itself is validated above for the basket-specific solver.
    replace(p,throw=36.).closed()
    a=E.setup(p)
    if step_flow and a.transfer:
        i=(p.cycles+1)//2
        old=a.period.copy()
        a.period[2*i-1]=mix(old[2*i-1],.868/p.tempo,p.recovery)*(1.+step_flow*.244)
        a.period[2*i]=mix(old[2*i],.704/p.tempo,p.recovery)*(1.+step_flow*.217)
        E.plant_transfer(a,a.sg,p.width,p.stagger,a.load,i,p.turn,p.move,.17)
        a.hub=a.move
        a.period=old
    E.handle(a)
    h=a.h.copy()
    # Share the turn with the stance. Return along the previous path after
    # release, retaining where the initial foot solver put both feet.
    target0=[]
    for k in range(p.cycles):
        j=int(np.argmin(abs(a.phase-k-.79)))
        target0.append(a.base[j]+mv(a.rot[j],V(0,-.15,.06)))
    midpoint=np.mean(target0,axis=0)
    target=midpoint*V(1,0,1)+V(-.117*a.sg,0,shift-.045)
    phase=np.mod(a.phase,1.)
    carry=ease(phase,.535,.762)*ease(phase,.963,.816)
    aim=unit(target-a.top*V(1,0,1))
    tool=yaw(-a.axis)
    delta=np.clip(wrap(yaw(aim)-tool),-.205,.205)
    # Small yaw correction in the hand-to-target frame. This leaves entry
    # and exit untouched, including the requested 51 degree source turn.
    a.h=h+smooth(carry*delta*.69,.053*a.hz)
    a.axes=ry(a.h)
    E.handle(a);E.respond(a)
    if step_flow and a.transfer:
        a.nominal-=p.recovery*step_flow*E.footing_bias(a,.028)
    late=E.warp_ahead(a.wave,p.hz,.124,.071)
    shiftAt=E.warp_ahead(a.wave,p.hz,advance,.071)
    a.turn+=a.sg*RAD*p.throw*.515*(late-shiftAt)
    a.twist+=a.sg*RAD*p.throw*.911*(late-shiftAt)
    a.target=mix(a.target,np.broadcast_to(target+EY*rim,a.target.shape),smooth(E.warp_ahead(carry,p.hz,.171,.08),p.hz*.073)[:,None]*.56)
    E.balance(a)
    # Reuse the spade itself; replace the ground scattering with timed flight.
    scene=E.draw(a)
    scene['blocks']=flat_room()['blocks']+container(target,width,rim)
    scene['name']='转身将土倒进同一个筐'
    scene['objects']=scene['objects'][:1]
    a.events=[];a.land=[];a.basket=target
    last=None; time=a.t
    for k in range(p.cycles):
        at=lambda v:int(np.argmin(abs(a.phase-(k+v))))
        first=at(.43)
        src=a.base[first]+mv(a.rot[first],V(0,-.212,.048));src[1]=0.
        if last is None or length(flat(src-last))>.14:
            scene['blocks']+=place_parts(src,ID,[round_shape([.0,-.007,0],.267,.148,[.523,.337,.216]),
               round_shape([.039,.006,-.064],.151,.352,[.465,.287,.167])])
            last=src
        a.events.extend([['入土',time[at(.415)]],['提铲',time[at(.588)]],['转向筐口',time[at(.708)]],['卸土',time[at(.794)]]])
        for j in range(3):
            sign=j-1;ci=at(.783+j*.012)
            # Travel with the blade until it tilts. Once free, only gravity
            # changes vertical velocity. All pieces have distinct endpoints.
            loc=V(.057*sign,-.135-.024*j,.067)
            tip=a.base+mv(a.rot,loc)
            rest=src+V(.063*sign,.075,.044*sign)
            spread=ry(2.398*k+j*2.094)@V(.078,0,.017)
            to=target+spread+EY*(.491*rim+.044+.022*k)
            start=tip[ci]
            up=np.clip(.17*a.hz*(tip[ci,1]-tip[ci-1,1]),-.04,.19)
            if start[1]<rim+.043 or to[1]>rim-.009:raise ValueError('Bucket out of reach for this many scoops')
            duration=(up+np.sqrt(up*up+19.62*(start[1]-to[1])))/9.81
            speed=(to-start)/duration;speed[1]=up
            if length(flat(speed))>2.43:raise ValueError('The spade is not over the basket')
            edge=(up+np.sqrt(up*up+19.62*(start[1]-rim)))/9.81
            radius=length(flat(start+speed*edge-target))
            if radius+.059>width-.011:raise ValueError('Soil would strike the rim')
            dt=np.clip(time-time[ci],0,duration)
            blend0=smoother(time,time[at(.37)],time[first]+.058)
            xyz0=mix(rest,tip,blend0[:,None])
            xyz0[ci:]=(start+dt[:,None]*speed-4.905*dt[:,None]**2*EY)[ci:]
            spin=blend(np.broadcast_to(ID,a.rot.shape),a.rot@xyz(PI/2),blend0)
            spin[ci:]=spin[ci]@xyz(-dt[ci:]*4.,dt[ci:]*sign*2.,dt[ci:]*2.37)
            scene['objects'].append(object_motion('土块'+str(3*k+j+1),time,xyz0,spin,[
             round_shape([.0,.0,0.],.047,.78,[.443,.268,.16]),round_shape([.012,.006,.031],.03,.971,[.623,.386,.257])]))
            a.land.append((float(radius),float(length(flat(speed))),float(duration)))
    if a.transfer:a.events.append(['挪步换位',a.step_at[0]])
    a.events=[[key,round(float(t),4)]for key,t in sorted(a.events,key=lambda v:v[1])]
    a.scene=scene
    x=fixq(from_world(a.root,a.r))
    return (x,a)if debug else x
