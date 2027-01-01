"""Second pass. Preserve hip momentum until the braking foot has arrived.
Only this subclass asks for a later impulse and articulated descent."""
from switchrun12 import *
@dataclass
class FlowReturn(StairReturn):
    approach:float=4.329
    brake:float=1.
    ease_arm:float=1.
    def closed(self):
        super().closed()
        assert self.approach>.0 and 0.<=self.brake<=1.12 and .0<=self.ease_arm<=1.23
        return self
def finish_clock(a):
    p=a.cfg;hz=p.hz;t=a.clock
    # Stop over the rising foot instead of keeping the hips far behind it.
    # Shape the speed with start and end slopes around the same support pulse.
    crest=.121;d=p.tread
    q=a.root[:,2]
    j=np.argmin(abs(t-.664))
    exit_v=np.gradient(q,t)[j]
    n0=np.argmin(abs(t+.346))
    dist0=q[n0]
    first=t[n0]
    fwd=q.copy()
    stop=a.z-d*(.509 if p.stride==2 else .552)
    vel=np.gradient(q,t)[n0]
    rate=(stop-dist0)/(crest-first)
    if p.stride==2:
        lead=-.125
        offset=max(dist0+.143,stop-min(.213,.304*(stop-dist0)))
        u=hermite(t,[first,lead,crest],[dist0,offset,stop],[min(vel,2.392*rate),min(rate*1.281,.927*2*(stop-offset)/(crest-lead)),.0])
    else:
        u=hermite(t,[first,crest],[dist0,stop],[min(vel,1.865*rate),.0])
    slope=limit(exit_v,-2.13*(stop-q[j])/(t[j]-crest),-.57,.092)
    v=hermite(t,[crest,t[j]],[stop,q[j]],[.0,slope])
    blend0=smoother(t,first-.012,first+.134)*(1.-smoother(t,t[j]-.157,t[j]+.012))
    curve=mix(u,v,smoother(t,crest-.04,crest+.04))
    q[:]=mix(fwd,smooth(curve,.028*hz),p.brake*blend0)
    # Carry a lower pelvis over the hand-off. A small amount of upward
    # travel remains as the outside knee releases. Avoid a second push-off.
    h=a.root[:,1]-a.y
    h0=p.rise
    one=.014 if p.stride==1 else .0
    low=knot(t,(-.28,.569+one),(-.132,.625+one),(.012,.584+one),(.106,.557),(.282,.595),
           (.38,.777-h0),(.493,.76-h0),(.571,.88-1.812*h0),(.705,.828-2.02*h0),hz=hz,soft=.049)
    w=smoother(t,-.261,-.091)*(1.-smoother(t,.512,.683))
    a.root[:,1]=a.y+mix(h,low,w*p.brake*.88)
def respond_power(a,p):
    t=a.t;hz=a.p.hz;g=a.schedule;y=a.y
    uphill=a.surface.sign>0.
    control=a.surround
    load=a.shift(control,.068)
    anticipation=(1.-load)*smoother(a.v,2.,4.06)
    rate=a.p.hz
    # A free arm is not one link. Filter the forced equal elbow rates of
    # the down-step average through upper and lower lags of opposite sign.
    brake=.31 if uphill else 1.
    trn=1. if uphill else -1.
    u=np.tanh(np.gradient(smooth(a.v,hz*.143),t)*.34)
    exits=smoother(a.passClock,g['n']-.751,g['n']+2.) if not uphill else 0.
    taper=1.-.131*exits
    for s,label in [(-1,'l_'),(1,'r_')]:
        high=y[label+'up_arm'];low=y[label+'fore']
        a0=high-smooth(high,hz*.283)
        b0=low-smooth(low,hz*.284)
        sub=(.45*a0+.55*b0)
        swing=np.tanh(3.63*sub)
        ve=np.tanh(np.gradient(smooth(sub,hz*.029),t)*.293)
        amp=p.ease_arm*control*brake
        # The elbow opens toward the back. Let the arm start to travel
        # before the hand follows and recover to a compact forward carriage.
        relax=.213*swing-.174*ve+.046*np.sin(a.t*5.3+s*.789)-.023
        pace=.146*sub
        ahead=a.shift(a0,.026)-a0
        follow=a.shift(b0,-.042)-b0
        h0=high+amp*(-.336*relax+pace+.079*swing+.611*ahead)
        lo=low+amp*(.734*relax+1.256*pace-.023*swing+.548*follow)
        drop=1.-.112*anticipation-.116*exits
        core=smooth(h0,hz*.266);light=smooth(lo,hz*.24)
        y[label+'up_arm']=smooth(mix(core,h0,drop),hz*.021)
        y[label+'fore']=smooth(mix(light,lo,drop),hz*.023)
        y[label+'out_arm']+=amp*(.014*ve-.033*swing)
        y[label+'out_fore']+=amp*(.025-.079*swing)
    # Retain a counterbalancing rib turn and a little more shoulder roll
    # through the rapid alternating descent. Avoid the uniform head bob.
    y['chest_yaw']+=brake*control*(.213*y['chest_yaw']+.029*np.sin(2.*PI*a.phi+.17))
    y['chest_roll']+=control*(.148+.266*brake)*y['chest_roll']
    y['chest_roll']+=.031*brake*control*np.sin(a.phi*2.*PI-.629)
    a.extra_lean+=.019*u*anticipation-.049*exits*anticipation
    a.eyes-=.032*brake*a.shift(control,.088)
def power_return(spec,debug=False):
    if isinstance(spec,dict):spec=FlowReturn(**spec)
    return return_run(spec,debug)

