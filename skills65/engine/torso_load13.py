"""Response of a carrying arm to a moving support.
Predictions are small local displacements, relative to the hip. The feed
never includes wrist, elbow, held object or the other hand.
"""
from light_load13 import *

def carriage_source(p,s,h):
    j=69 if s<0 else 83
    sh=7 if s<0 else 33
    obs=observations(p[1],p[j],p[j+1],p[j+2],p[j+3],p[154-j],s,h)
    frame=ry(-obs['angle'])
    def adv(col):return mv(frame,col)*V(s,1.,1.)
    def markers(a,b):
        middle=(p[a]+p[b])*.5
        difference=(p[a]-p[b])*.5
        rel=adv(middle-p[1])
        return np.hstack((rel,adv(difference)))
    upper=markers(sh,40-sh)
    lower=markers(j,152-j)
    # Wrist motion relative to the moving hip is conditioned on how
    # the shoulders sway and turn and on the distance between the feet.
    torso=rhythmic(upper,h)/np.array([.022,.006,.021,.014,.011,.029])
    pelvis=rhythmic(lower[:,3:],h)/np.array([.015,.008,.024])
    lean=rhythmic(adv(p[3]-p[1]),h)/np.array([.016,.008,.012])
    return obs,torso,pelvis,lean

def chest_features(sample,h,block):
    obs,torso,pelvis,lean=sample
    legs=load_basis(obs,h,1)
    pace=np.clip((smooth(obs['pace'],h*.24)-2.1)/1.7,-1.,1.)
    body=np.hstack([torso,pelvis,lean])
    deriv=np.gradient(smooth(body,.05*h),axis=0)*h*.082
    if block==0:return legs
    if block==1:return body
    if block==2:return np.hstack((legs,torso))
    pack=np.hstack((legs,body))
    if block==3:return pack
    if block==4:return np.hstack((pack,deriv))
    if block==5:return np.hstack((pack,pack*pace[:,None]))
    if block==6:return np.hstack((pack,deriv,pack*pace[:,None]))
    if block==7:return np.hstack((legs,legs*pace[:,None]))
    raise ValueError('unknown upper body conditioning')

def response(source,h,model):
    # Preserve the same frequency range as the measured movement.
    # Output scales are learned on the development clips only.
    X=chest_features(source,h,int(model['mode']))
    cap=model['scale']
    return cap*np.tanh((X@model['coef'])/cap)
