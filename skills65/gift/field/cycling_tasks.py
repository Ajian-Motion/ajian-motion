"""A small demonstration. Controls and timing only, no reference paths."""
from ride import *
def preview():
    return [(Ride(4.25,69.,0.,CITY,3.48,phase=.24,compact=0.),'坐姿骑行'),
            (Ride(4.75,109.,1.,TRAIL,5.29,compact=.935,phase=1.04),'离座发力')]
def journey(seconds=11.8,frame=TRAIL,turn=1.,preference=1):
    """Seat → rise → accelerate → freewheel → brake → sit and pedal again.
    Times are high-level cues. A single physical crank advances throughout.
    """
    t=np.arange(round(seconds*HZ)+1)/HZ
    ref=t*11.8/seconds
    def span(a,b):
        x=np.clip((ref-a)/(b-a),0.,1.)
        return x**3*(10.-15.*x+6.*x*x)
    out=span(1.77,3.19)
    back=span(8.31,9.58)
    stand=out-back
    # Stop the crank near a vertical pedal on entering the coast.
    rpm=(72.+38.*span(1.53,3.77))*(1.-span(4.86,5.94))+76.*span(9.16,10.54)
    end=integral(rpm*TAU/60.)[np.searchsorted(ref,6.1)]
    phase=wrap0((np.pi if preference==1 else 0.)-end)
    # Compact repositioning during the freewheel. Crease-free crank rate
    # obtained by integrating a quarter revolution, never a phase teleport.
    u=np.clip((ref-5.965)/.54,0.,1.)
    g=u*u*(3.-2.*u)
    gliding=1.-ease(rpm,7.,59.)
    rate=np.r_[0.,np.diff(g)]*HZ*60./4.
    rpm=rpm+rate
    phase-=np.pi*.5
    prep=span(5.53,5.97)*(1.-g)
    speed=3.54+2.43*span(1.91,4.65)-.25*span(5.12,6.67)-3.37*span(6.54,8.04)+1.53*span(9.49,11.63)
    direction=turn*(7.3*(span(.42,1.64)-span(2.13,3.47))-10.6*(span(5.17,6.58)-span(6.62,7.84)))
    progress=np.clip((ref-6.53)/1.60,0.,1.)
    return Ride(seconds,rpm,stand,frame,speed=speed,direction_rate=direction,
               phase=phase,compact=.71,brake=progress,front_fraction=.23,pressure=.69,free=gliding,position=prep)
def make():
    t=generate(journey())
    return t
