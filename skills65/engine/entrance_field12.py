"""One learned motion-space response for opening a hinged door while
advancing. The animator chooses intent and contact type. The gait controller
sets speed and support. No per-animation record is loaded."""
from grip12 import *
from scipy.fft import idct
COLUMNS=('turn','lean','roll','waist','head','look','vertical','forward','side','reach','bend','palm','swing','height')
N_OPEN=64
K_OPEN=11
CLOCK=np.linspace(-.748,1.237,N_OPEN)
def rate_open(v):return np.clip(.46+.366*v,.74,1.264)
def design(v,lever,crossing,long,support):
    c=float(crossing);h=float(lever);b=float(long)
    a=np.clip(support,-1.,1.)
    y=(float(v)-1.428)/.72
    return np.array([1.,c,h,b,a,y,.64*a*a,.6*c*h,.68*h*b,.43*c*b,.6*h*a,.6*a*b,.52*a*c,.46*y*h,.38*y*c])
def model_curve(weight,clock):
    v=idct(weight,type=2,axis=0,norm='ortho',n=N_OPEN)
    return CubicSpline(CLOCK,v,axis=0)(np.clip(clock,CLOCK[0],CLOCK[-1]))
@lru_cache(maxsize=1)
def open_params():
    with np.load(model_folder()/'I4/door.npz',allow_pickle=False)as z:return z['coef']
def response(clock,speed,lever,crossing,long,support):
    fv=design(speed,lever,crossing,long,support)
    wi=np.tensordot(fv,open_params(),axes=1)
    return SimpleNamespace(**dict(zip(COLUMNS,model_curve(wi,clock).T)))
