import os
from luggage13 import *
from case_plan13 import plan_case
from pathlib import Path
def approach_shift(a,hand):
    # Distribute the extra distance to the last support foot among prior free swings.
    # Keep both contacts fixed while loaded; remove the temporary offset in the
    # closing swing of the opposite foot. The final stance and lift remain exact.
    t=a.t;slot=a.support[-1];s=int(hand>0)
    shift=slot.step
    R=a.R[-1];dx,_,dz=R.T@shift
    delta=R@V(.30*dx,0.,max(0.,dz))
    if length(delta)<.001:return
    def intervals(f):
        y=f['ank'][:,1]>.09
        spans=np.flatnonzero(np.diff(np.r_[0,y,0])).reshape(-1,2)
        # Disregard an isolated threshold crossing. One sample has no swing interval.
        return spans[spans[:,1]-spans[:,0]>=2]
    left=intervals(a.feet[1-s]);right=intervals(a.feet[s])
    if len(right)<2 or len(left)<2:return
    toe,end=right[-1]
    if left[-1,1]<=end:return
    at=t[end-1]
    span=min(at-a.t0-1.45,2.61)
    if span<1.:return
    def weight(q):
        return smoother(q,at-span,at+.13)
    for k,allsteps in ((s,right),(1-s,left)):
        # During a swing, transition between two adjacent fixed planting offsets.
        prev=0.
        for m,(i,j)in enumerate(allsteps):
            final=(m==len(allsteps)-1)
            height=0. if final else weight((t[j]+t[allsteps[m+1,0]])*.5)
            u=smoother(t,t[i],t[j-1])
            a.feet[k]['ank']+=u[:,None]*(height-prev)*delta
            prev=height
    # Keep pelvis and free hand in the walking frame, blending back as we stop.
    remain=(a.root[-1]-a.root)@R[:,2]
    # Retain forward speed through touchdown. Fade with remaining distance,
    # including its derivative, rather than stopping twice before release.
    extent=max(.415,2.85*dz)
    q=np.clip((remain+.008)/extent,0.,1.)
    gain=smoother(max(dz,0.),.073,.145)
    w=weight(t)*mix(smoother(remain,-.018,max(.34,2.*dz)),1.-(1.-q)**1.7,gain)
    w*=smoother(t,at+1.,at+.54)
    a.root+=w[:,None]*delta
    if gain>0.:
        # Limit braking along the path only; leave the step height and sway intact.
        along=a.root@R[:,2]
        zone=smoother(t,at-.42,at-.16)*smoother(t,at+.80,at+.45)
        corrected=gain*zone*(smooth(along,.092*a.hz)-along)
        a.root+=corrected[:,None]*R[:,2]
def optimize_case(c,profile=None,net=None):
 if net is None:
  with np.load(Path(os.environ['AM12_MODELS'])/'Grip23/stance.npz',allow_pickle=False)as f:net=dict(f)
 a,d=prepare_case(c,profile);p=a.p;a.stance_net=net
 plan_case(a,p.side,(a.t0,a.t1),a.grips,p.fill,.5*c.width)
 approach_shift(a,p.side)
 y=desired(a,d,1.)
 draft=copy.copy(a);draft.root=a.root.copy();draft.r=a.r.copy();draft.feet=[w.copy()for w in a.feet]
 trial=contact19(draft,y)
 error=settle(draft,p.side,(a.t0,a.t1),trial,c.weight)
 a.root+=mv(a.R,error)
 return dress_case(a,contact19(a,y),c)
def solve_preset(mode,cfg):
 if mode!='LuggageSupport':raise ValueError(mode)
 x,a=optimize_case(Luggage(**cfg));return x,object_tracks(a.scene,a.hz,len(x)),a.events
