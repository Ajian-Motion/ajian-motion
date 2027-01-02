"""Separately govern a steady load and the angular motion of its carrier."""
from tray_field import *
from am import smoother
def effort(f):
    # Remove the alternating pelvic twist from the direction of travel.
    step=roll(f.dt,.268)
    return np.abs(step)
def soften(f,spin,gain,coeff):
    band=effort(f)
    onset,full,seconds,amount=coeff['onset'],coeff['full'],coeff['seconds'],coeff['amount']
    strength=smoother(band,onset,full)
    z=1.-gain*amount*(1.-strength)
    slow=roll(spin,float(seconds))
    return slow+(spin-slow)*z
