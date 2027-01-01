/* The heavy loops of physics.js, compiled to WebAssembly. The same laws, the same weights and the same steps.
   One instance holds one body and one solve at a time. kernel.js fills the memory and decides what happens when.

   Two things are done in another order than in physics.js, which halves the work and changes nothing else:
   - The floor forces F are solved away before the squares are formed. With rows r = G q + A F, weights W on the rows and
     L on the forces, what is left for the poses is G' P G with 1/P = 1/W + A (1/L) A'. That is a small matrix, one row
     for each joint between the floor and the hips.
   - Squares are gathered for pairs of frames first, and handed to the control poses once per frame, not three times.

   Build: see build_kernel.py. No library is used. */
#include <wasm_simd128.h>
typedef double D;
typedef int I;
typedef unsigned char U;
typedef v128_t V;
#define API(name) __attribute__((export_name(#name)))
#define LOAD(p) wasm_v128_load(p)
#define SAVE(p,v) wasm_v128_store(p,v)
#define ALL(x) wasm_f64x2_splat(x)
#define ADD(a,b) wasm_f64x2_add(a,b)
#define SUB(a,b) wasm_f64x2_sub(a,b)
#define MUL(a,b) wasm_f64x2_mul(a,b)
#define MADD(a,b,c) ADD(MUL(a,b),c)     /* a b + c */
#define LESS(a,b,c) SUB(c,MUL(a,b))     /* c - a b */
#define SUM(v) (wasm_f64x2_extract_lane(v,0)+wasm_f64x2_extract_lane(v,1))
#define root __builtin_sqrt
#define size_of __builtin_fabs
#define FOR(i,n) for(I i=0;i<(n);i++)
enum{MJ=32,MD=72,MC=16,MS=32,ML=32,MP=192,MX=24,MR=3*MJ+6,MF=3*MC};

static inline D most(D a,D b){return a>b?a:b;}
static inline D least(D a,D b){return a<b?a:b;}
static void clear(D*p,I n){__builtin_memset(p,0,(unsigned long)n*8);}
static void copy(D*to,const D*from,I n){__builtin_memcpy(to,from,(unsigned long)n*8);}

/* ---- the body. kernel.js writes these once */
static I nj,nd,nc,ns,nl,np;
static I parent[MJ],first[MJ],count[MJ],segj[MS],touch[MC],limbj[ML],pairs[2*MP];
static D offset[3*MJ],stance[9*MJ],hinge[3*MJ],mass[MJ],limit[MJ],segm[MS],segf[3*MS],segs[9*MS],spot[3*MC],limb[7*ML];
static D low[MD],high[MD],fast[MD],soft[16];
enum{EFFORT,STRAIN,FLOOR,GRIP,CLEAR,RANGE,PUSH,EVEN,EASE,APART,RUSH,CLOSE,FRICTION};
static U carries[MJ][MJ];                                      /* carries[a][b]: b hangs on a, or is a */
static I chain[MJ][MJ],links[MJ];                              /* from the hips to a joint */

/* ---- the job. Set by prepare() */
static I n,nk,nz,blocks,reach,holds,ties,seats,tz,nx;          /* tz: three poses of unknowns. nx: clocks that are free now */
static D *ref,*level,*rest,*restw,*key,*keyw,*still,*hover,*brake,*muscle,*price,*aimw,*aime,*impulse,*wishv,*wishw;
static D *gap,*mid,*al,*fore,*back,*weight,*holdw,*holdo,*tieby,*tiebase,*tiew,*sign,*sense,*share,*clock;
static I *start,*into,*home,*node,*seat,*holdj,*tiej;static U*on;
static D *q0,*q1,*F0,*F1,*B,*work,*g,*step,*border,*corner,*cornerg,*dz,*dF,*dh;
typedef struct{D*P,*R,*A,*MC_,*K0,*K1,*C;}State;static State S,T;    /* the movement as it is, and the one on trial */
static D gravity,strike[3];static I has_clock,has_brake,has_muscle,has_aim,struck,has_wish,struck_at;      /* what this job makes use of */
static I plain0,plain1,lead;                                   /* control poses in here have unknowns of their own */

extern unsigned char __heap_base;
static unsigned long top;
static void*take(long bytes){void*p=(void*)top;top+=(unsigned long)((bytes+15)&~15L);return p;}
#define DS(k) ((D*)take(8L*(k)))
#define IS(k) ((I*)take(4L*(k)))
static State state(void){State s={DS(3*n*nj),DS(9*n*nj),DS(3*n*nd),DS(3*n*nj),DS(9*n*nj),DS(9*n*nj),DS(3*n*nc)};return s;}

/* Unknowns. A group is a set of joints whose effort feels the same unknowns, so that their rows can be stored side by side. */
typedef struct{I d,w,rows,joints[MJ],members,spots;I cols[MD],where[MD],spot_[3*MD],run[MD],inside[MD];D*G;}Group;
static Group group[MJ];static I groups,of[MJ],row_of[MJ];
typedef struct{I nr,na;D*L,*G,*u,*bf,*inv,*ce;I start_[MR],joint[MR/3+2];}Keep;
static Keep*kept;static D*keepG;static I keep_size;
static D *Hf,*half,*upper,*lower,*gc,*dc,*pack,*square;

/* ---- small mathematics */
static void sincos_(D x,D*s,D*c){
 D k=__builtin_rint(x*0.63661977236758134308),r=((x-k*1.57079632673412561417e+00)-k*6.07710050630396597660e-11)-k*2.02226624879595063154e-21,z=r*r;
 D sn=r+r*z*(-1.66666666666666324348e-01+z*(8.33333333332248946124e-03+z*(-1.98412698298579493134e-04+z*(2.75573137070700676789e-06+z*(-2.50507602534068634195e-08+z*1.58969099521155010221e-10)))));
 D cs=1-.5*z+z*z*(4.16666666666666019037e-02+z*(-1.38888888888741095749e-03+z*(2.48015872894767294178e-05+z*(-2.75573143513906633035e-07+z*(2.08757232129817482790e-09+z*-1.13596475577881948265e-11)))));
 switch((I)k&3){case 0:*s=sn;*c=cs;break;case 1:*s=cs;*c=-sn;break;case 2:*s=-sn;*c=-cs;break;default:*s=-cs;*c=sn;}
}
static void turn(D x,D y,D z,D*R,D*J){
 D s=x*x+y*y+z*z,t=root(s),a,b,c;
 if(t<1e-3){a=1-s/6;b=.5-s/24;c=1./6-s/120;}else{D sn,cs;sincos_(t,&sn,&cs);a=sn/t;b=(1-cs)/s;c=(1-a)/s;}
 D d=1-b*s;
 R[0]=d+b*x*x;R[1]=b*x*y-a*z;R[2]=b*x*z+a*y;R[3]=b*x*y+a*z;R[4]=d+b*y*y;R[5]=b*y*z-a*x;R[6]=b*x*z-a*y;R[7]=b*y*z+a*x;R[8]=d+b*z*z;
 J[0]=a+c*x*x;J[1]=c*x*y-b*z;J[2]=c*x*z+b*y;J[3]=c*x*y+b*z;J[4]=a+c*y*y;J[5]=c*y*z-b*x;J[6]=c*x*z-b*y;J[7]=c*y*z+b*x;J[8]=a+c*z*z;
}
static inline void times(const D*A,const D*M,D*out){
 for(I i=0;i<9;i+=3){D x=A[i],y=A[i+1],z=A[i+2];out[i]=x*M[0]+y*M[3]+z*M[6];out[i+1]=x*M[1]+y*M[4]+z*M[7];out[i+2]=x*M[2]+y*M[5]+z*M[8];}
}
static inline void at(const State*s,I t,I j,const D*o,D*out){
 const D*P=s->P+3*(t*nj+j),*R=s->R+9*(t*nj+j);
 FOR(i,3)out[i]=P[i]+R[3*i]*o[0]+R[3*i+1]*o[1]+R[3*i+2]*o[2];
}

/* ---- where everything is: joints, turning axes, sole points, and the products of mass and place beyond each joint */
static void pose(State*s,const D*q,I t){
 D E[9],J[9],M1[9];
 FOR(j,nj){
  I v=t*nj+j,h=t*nj+parent[j],k=t*nd+first[j];D*P=s->P+3*v,*R=s->R+9*v,*A=s->A+3*k;const D*M;
  if(j){const D*Q=s->P+3*h,*o=offset+3*j;M=s->R+9*h;FOR(i,3)P[i]=Q[i]+M[3*i]*o[0]+M[3*i+1]*o[1]+M[3*i+2]*o[2];}
  else{FOR(i,3)P[i]=q[k+i];clear(A,9);A[0]=A[4]=A[8]=1;k+=3;A+=9;M=ref+9*t;}
  if(count[j]==1){
   const D*x=hinge+3*j;D a=q[k];turn(a*x[0],a*x[1],a*x[2],E,J);
   FOR(i,3)A[i]=M[3*i]*x[0]+M[3*i+1]*x[1]+M[3*i+2]*x[2];
  }else{
   turn(q[k],q[k+1],q[k+2],E,J);
   FOR(i,3){D a=M[3*i],b=M[3*i+1],d=M[3*i+2];FOR(l,3)A[3*l+i]=a*J[l]+b*J[3+l]+d*J[6+l];}
  }
  times(M,E,M1);times(M1,stance+9*j,R);
 }
 FOR(c,nc)at(s,t,touch[c],spot+3*c,s->C+3*(t*nc+c));
}
static void moments(State*s,I t){
 D*C=s->MC_+3*t*nj,*K0=s->K0+9*t*nj,*K1=s->K1+9*t*nj;clear(C,3*nj);clear(K0,9*nj);clear(K1,9*nj);
 FOR(e,ns){
  I j=segj[e];D m=segm[e];const D*f=segf+3*e,*P=s->P+3*(t*nj+j),*R=s->R+9*(t*nj+j);D Q[9],x[3];
  FOR(i,3)x[i]=R[3*i]*f[0]+R[3*i+1]*f[1]+R[3*i+2]*f[2];
  FOR(i,3)C[3*j+i]+=m*P[i]+x[i];
  times(R,segs+9*e,Q);
  FOR(ahead,2){
   if(t+ahead>=n)break;
   const D*P2=P+3*ahead*nj,*R2=R+9*ahead*nj;D*K=(ahead?K1:K0)+9*j;
   FOR(i,3){
    D a=R2[3*i],b=R2[3*i+1],c=R2[3*i+2],o=P2[i],u=m*o+a*f[0]+b*f[1]+c*f[2];
    FOR(r,3)K[3*r+i]+=P[r]*u+x[r]*o+Q[3*r]*a+Q[3*r+1]*b+Q[3*r+2]*c;
   }
  }
 }
 for(I j=nj-1;j>0;j--){I h=parent[j];FOR(i,3)C[3*h+i]+=C[3*j+i];FOR(i,9){K0[9*h+i]+=K0[9*j+i];K1[9*h+i]+=K1[9*j+i];}}
}
API(place) void place(I trial){State*s=trial?&T:&S;const D*q=trial?q1:q0;FOR(t,n){pose(s,q,t);if(t)moments(s,t-1);}moments(s,n-1);}

/* ---- what each joint must exert in frame t, and what the whole body lacks */
static D need[3*MJ],moment[9*MJ],effort[3*MJ];
static void dynamics(const State*s,const D*F,I t){
 const D*MC0=s->MC_+3*t*nj,*MC1=MC0+3*nj,*MCb=MC0-3*nj,*K0=s->K0+9*t*nj,*K1=s->K1+9*t*nj,*Kb=K1-9*nj,*P=s->P+3*t*nj,*C=s->C+3*t*nc;
 D a=al[t],f=fore[t],b=back[t];
 FOR(j,nj){
  D*N=need+3*j,*M=moment+9*j;const D*k=K1+9*j,*kb=Kb+9*j,*k0=K0+9*j;
  FOR(i,3)N[i]=a*(f*MC1[3*j+i]+b*MCb[3*j+i]-2*MC0[3*j+i]);
  N[1]+=mass[j];
  FOR(i,3)FOR(l,3)M[3*i+l]=a*(f*k[3*i+l]+b*kb[3*l+i]-2*k0[3*i+l]);
  FOR(i,3)M[3*i+1]+=MC0[3*j+i];
 }
 FOR(c,nc){
  if(!on[t*nc+c])continue;
  const D*o=C+3*c,*f3=F+3*(t*nc+c);D x=f3[0],y=f3[1],z=f3[2];
  for(I j=touch[c];j>=0;j=parent[j]){need[3*j]-=x;need[3*j+1]-=y;need[3*j+2]-=z;FOR(i,3){D u=o[i];moment[9*j+3*i]-=u*x;moment[9*j+3*i+1]-=u*y;moment[9*j+3*i+2]-=u*z;}}
 }
 if(struck){
  D x=impulse[3*t]/mid[t],y=impulse[3*t+1]/mid[t],z=impulse[3*t+2]/mid[t],hit[3];
  if(x!=0||y!=0||z!=0){
   at(s,t,struck_at,strike,hit);
   for(I j=struck_at;j>=0;j=parent[j]){need[3*j]-=x;need[3*j+1]-=y;need[3*j+2]-=z;FOR(i,3){D u=hit[i];moment[9*j+3*i]-=u*x;moment[9*j+3*i+1]-=u*y;moment[9*j+3*i+2]-=u*z;}}
  }
 }
 FOR(j,nj){
  const D*M=moment+9*j,*p=j?P+3*j:MC0,*N=need+3*j;D x=p[0],y=p[1],z=p[2];
  effort[3*j]=M[5]-M[7]-(y*N[2]-z*N[1]);effort[3*j+1]=M[6]-M[2]-(z*N[0]-x*N[2]);effort[3*j+2]=M[1]-M[3]-(x*N[1]-y*N[0]);
 }
}
static D outside(D x,D y,D z){D mu=soft[FRICTION],f=root(x*x+z*z),slip=f-mu*y;return slip<=0?0:mu*f<=-y?(1+mu*mu)*(f*f+y*y):slip*slip;}
/* Both ends of every limb, then the nearest points of two of them. Returns how deep they overlap. */
static D tip[6*ML],X[3],Y[3];
static void limbs(const State*s,I t){FOR(i,nl){at(s,t,limbj[i],limb+7*i,tip+6*i);at(s,t,limbj[i],limb+7*i+3,tip+6*i+3);}}
static D apart_[MP];
static D overlap(I pair){
 I i=pairs[2*pair],k=pairs[2*pair+1];const D*o=tip+6*i,*p=tip+6*k;
 {D x=o[0]+o[3]-p[0]-p[3],y=o[1]+o[4]-p[1]-p[4],z=o[2]+o[5]-p[2]-p[5];if(x*x+y*y+z*z>apart_[pair])return -1;}D ux=o[3]-o[0],uy=o[4]-o[1],uz=o[5]-o[2],vx=p[3]-p[0],vy=p[4]-p[1],vz=p[5]-p[2],wx=o[0]-p[0],wy=o[1]-p[1],wz=o[2]-p[2];
 D a=ux*ux+uy*uy+uz*uz,e=vx*vx+vy*vy+vz*vz,b=ux*vx+uy*vy+uz*vz,c=ux*wx+uy*wy+uz*wz,f=vx*wx+vy*wy+vz*wz,d=a*e-b*b;
 D s=d>1e-9*a*e?most(0,least(1,(b*f-c*e)/d)):.5,v=(b*s+f)/e;
 if(v<0){v=0;s=most(0,least(1,-c/a));}else if(v>1){v=1;s=most(0,least(1,(b-c)/a));}
 X[0]=o[0]+s*ux;X[1]=o[1]+s*uy;X[2]=o[2]+s*uz;Y[0]=p[0]+v*vx;Y[1]=p[1]+v*vy;Y[2]=p[2]+v*vz;
 D x=X[0]-Y[0],y=X[1]-Y[1],z=X[2]-Y[2];return limb[7*i+6]+limb[7*k+6]-root(x*x+y*y+z*z+1e-8);
}
static inline void outward(const D*R,const D*e,D*out){FOR(i,3)out[i]=R[3*i]*e[0]+R[3*i+1]*e[1]+R[3*i+2]*e[2];}

static D cost_at(const State*s,const D*q,const D*F,D W,I t){
 const D*P=s->P,*C=s->C;dynamics(s,F,t);
 D dt=gap[t],m0=mid[t],pause=has_clock?root(dt*m0):dt,up=fore[t],un=back[t],e=0;
 FOR(i,3){D a=need[i],b=effort[i];e+=W*(a*a+3*b*b);}
 for(I j=1;j<nj;j++){
  D k=gravity/limit[j],x=k*effort[3*j],y=k*effort[3*j+1],z=k*effort[3*j+2],m=x*x+y*y+z*z,over=root(m+1e-8)-1;
  if(has_muscle&&muscle[6*j]!=0){const D*R=s->R+9*(t*nj+j);FOR(i,3){D u=R[i]*x+R[3+i]*y+R[6+i]*z;e+=soft[EFFORT]*muscle[6*j+2*i+(u<0?1:0)]*u*u;}}
  else e+=soft[EFFORT]*price[j]*m;
  if(over>0)e+=soft[STRAIN]*over*over;
  if(has_aim&&aimw[t]!=0){D held[3];outward(s->R+9*(t*nj+j),aime+3*(t*nj+j),held);FOR(i,3){D u=k*(effort[3*j+i]-held[i]);e+=aimw[t]*u*u;}}
 }
 FOR(c,nc){
  I i=t*nc+c,o=3*i;D h=C[o+1]-level[i];
  if(on[i]){
   e+=soft[FLOOR]*h*h+soft[PUSH]*outside(F[o],F[o+1],F[o+2]);
   FOR(l,3)e+=soft[EVEN]*F[o+l]*F[o+l];
   if(on[i+nc])FOR(l,3){D u=(C[o+3*nc+l]-C[o+l])/pause;e+=soft[GRIP]*u*u;}
  }else{
   if(h<0)e+=soft[FLOOR]*h*h;
   if(has_brake&&brake[i]!=0)for(I l=0;l<3;l+=2){D u=(C[o+3*nc+l]-C[o+l])/pause;e+=brake[i]*u*u;}
  }
 }
 FOR(j,nj){D h=hover[j]-P[3*(t*nj+j)+1];if(h>0)e+=soft[CLEAR]*h*h;}
 limbs(s,t);
 FOR(i,np){D d=overlap(i);if(d>0)e+=soft[APART]*d*d;}
 FOR(h,holds){
  D w=holdw[h*n+t];if(w==0)continue;
  at(s,t,holdj[2*h],holdo+6*h,X);at(s,t,holdj[2*h+1],holdo+6*h+3,Y);FOR(i,3)e+=w*(X[i]-Y[i])*(X[i]-Y[i]);
 }
 FOR(h,ties){D u=q[t*nd+tiej[2*h]]-tieby[h*n+t]*q[t*nd+tiej[2*h+1]]-tiebase[h*n+t];e+=tiew[h*n+t]*u*u;}
 e*=m0;
 D hush=still[t]*still[t]/dt,ag=al[t]*gravity,ease=has_clock?soft[EASE]*m0*ag*ag:soft[EASE]/(dt*dt*dt);
 FOR(k,nd){
  I o=t*nd+k;D v=q[o],u=q[o+nd]-v,a=up*u-un*v+un*q[o-nd],r=v-rest[k],d=v-key[o],hi=v-high[k],lo=low[k]-v,rush=size_of(u)-fast[k]*dt;
  e+=hush*u*u+ease*a*a+restw[k]*m0*r*r+keyw[o]*d*d;
  if(rush>0)e+=soft[RUSH]/dt*rush*rush;
  if(hi>0)e+=soft[RANGE]*m0*hi*hi;else if(lo>0)e+=soft[RANGE]*m0*lo*lo;
 }
 if(has_wish)FOR(i,2){I o=3*t*nj+2*i;D u=s->MC_[o+3*nj]-s->MC_[o]-wishv[2*t+i]*dt;e+=wishw[t]/dt*u*u;}
 return e;
}
API(cost) D cost(I trial,D W){D e=0;for(I t=1;t<n-1;t++)e+=trial?cost_at(&T,q1,F1,W,t):cost_at(&S,q0,F0,W,t);return .5*e;}
static D lacks[4];
API(lack) D*lack(void){
 D f=0,m=0,v=0,dip=0;
 for(I t=1;t<n-1;t++){
  dynamics(&S,F0,t);FOR(i,3){f+=need[i]*need[i];m+=effort[i]*effort[i];}
  FOR(c,nc){
   I i=t*nc+c,o=3*i;dip=most(dip,-S.C[o+1]);
   if(on[i]&&on[i+nc]&&F0[o+1]>.1&&F0[o+3*nc+1]>.1){D x=(S.C[o+3*nc]-S.C[o])/gap[t],z=(S.C[o+3*nc+2]-S.C[o+2])/gap[t];v=most(v,x*x+z*z);}
  }
 }
 lacks[0]=root(f/(n-2));lacks[1]=root(m/(n-2));lacks[2]=root(v);lacks[3]=dip;return lacks;
}

/* ---- how strongly the three rows of a joint count: a symmetric matrix and a slope */
static D hold[9],dt_;static const D*turned;static I now;static D aimed;
static void weigh(I j,D W,I pass){
 if(j){
  D s=gravity/limit[j],x=s*effort[3*j],y=s*effort[3*j+1],z=s*effort[3*j+2],size=root(x*x+y*y+z*z+1e-8),over=most(0,size-1),pay=soft[STRAIN]*over/size,k=over>0?soft[STRAIN]/(size*size*size):0;
  if(has_muscle&&muscle[6*j]!=0){
   const D*r=turned+9*j;D a=pay+k*x*x,b=k*x*y,c=k*x*z,d=pay+k*y*y,e=k*y*z,f=pay+k*z*z,l0=pay*x,l1=pay*y,l2=pay*z;
   FOR(i,3){D p=r[i],q=r[3+i],v=r[6+i],u=p*x+q*y+v*z,w=soft[EFFORT]*muscle[6*j+2*i+(u<0?1:0)];a+=w*p*p;b+=w*p*q;c+=w*p*v;d+=w*q*q;e+=w*q*v;f+=w*v*v;l0+=w*u*p;l1+=w*u*q;l2+=w*u*v;}
   D h=dt_*s*s,g=dt_*s;hold[0]=h*a;hold[1]=h*b;hold[2]=h*c;hold[3]=h*d;hold[4]=h*e;hold[5]=h*f;hold[6]=g*l0;hold[7]=g*l1;hold[8]=g*l2;
  }else{
   pay+=soft[EFFORT]*price[j];D h=dt_*s*s,e=h*pay,l=dt_*s*pay;k*=h;
   hold[0]=e+k*x*x;hold[1]=k*x*y;hold[2]=k*x*z;hold[3]=e+k*y*y;hold[4]=k*y*z;hold[5]=e+k*z*z;hold[6]=l*x;hold[7]=l*y;hold[8]=l*z;
  }
  if(aimed!=0){D w=aimed*dt_*s*s,held[3];outward(turned+9*j,aime+3*(now*nj+j),held);hold[0]+=w;hold[3]+=w;hold[5]+=w;FOR(i,3)hold[6+i]+=w*(effort[3*j+i]-held[i]);}
 }else{
  D w=(pass?1:3)*W*dt_;const D*r=pass?need:effort;hold[0]=hold[3]=hold[5]=w;hold[1]=hold[2]=hold[4]=0;FOR(i,3)hold[6+i]=w*r[i];
 }
}
static void enter_frame(const State*s,I t){now=t;turned=s->R+9*t*nj;dt_=mid[t];aimed=has_aim?aimw[t]:0;}
/* The cost of one force alone: a 3x3 matrix and a slope. Soles push, never pull, and stay inside the friction cone. */
static void cone(const D*f,D*M,D*b){
 D mu=soft[FRICTION],x=f[0],y=f[1],z=f[2],h=root(x*x+z*z),slip=h-mu*y,e=soft[PUSH]*dt_,away=mu*h<=-y?e*(1+mu*mu):0,a=soft[EVEN]*dt_+(slip>0?away:0);
 clear(M,9);M[0]=M[4]=M[8]=a;b[0]=a*x;b[1]=a*y;b[2]=a*z;
 if(slip>0&&away==0){
  D d[3]={x/h,-mu,z/h},c=e*slip/h,p[3]={-d[2],0,d[0]};
  FOR(l,3){b[l]+=e*slip*d[l];FOR(r,3)M[3*l+r]+=e*d[l]*d[r]+c*p[l]*p[r];}
 }
}
static void invert3(const D*M,D*o){                             /* symmetric and positive */
 D a=M[0],b=M[1],c=M[2],d=M[4],e=M[5],f=M[8],A=d*f-e*e,B_=c*e-b*f,C_=b*e-c*d,det=1/(a*A+b*B_+c*C_);
 o[0]=A*det;o[1]=o[3]=B_*det;o[2]=o[6]=C_*det;o[4]=(a*f-c*c)*det;o[5]=o[7]=(b*c-a*e)*det;o[8]=(a*d-b*b)*det;
}

/* ---- the floor's part of a frame: rows of the joints between the soles and the hips, deepest first, then the hips twice:
   what they must exert, and the force the whole body lacks. A force F on a sole changes the row of a joint by (a - h) F,
   where a and h are the levers of the sole and of the joint about the mass centre. So all soles beyond a joint are summed
   up in three small matrices, Q = 1/L, N = a/L and K = a/L a', and each joint hands its sum to the next one. */
static I nr,na,act[MC],rowj[MR/3+2],skip[MR],rowat[MJ+1],own[MC],next_[MR/3+2];
static D grab[MC][9],hook[MR/3+2][9],lam[MC][9],bf[MF],M_[MR*MR],lb[MR],uu[MR],wi[9];
static inline void lever(D x,D y,D z,D*a){a[0]=a[4]=a[8]=0;a[1]=z;a[2]=-y;a[3]=-z;a[5]=x;a[6]=y;a[7]=-x;}
static void soles(const State*s,I t){
 const D*C=s->C+3*t*nc,*P=s->P+3*t*nj,*o=s->MC_+3*t*nj;U used[MJ];FOR(j,nj)used[j]=0;
 na=0;FOR(c,nc)if(on[t*nc+c]){act[na++]=c;for(I j=touch[c];j>0&&!used[j];j=parent[j])used[j]=1;}
 I k=0;for(I j=nj-1;j>0;j--)if(used[j]){rowat[j]=k;rowj[k]=j;lever(P[3*j]-o[0],P[3*j+1]-o[1],P[3*j+2]-o[2],hook[k]);k++;}
 rowat[0]=k;rowj[k]=0;clear(hook[k],9);k++;rowj[k++]=0;nr=3*k;FOR(b,k-2)next_[b]=rowat[parent[rowj[b]]];next_[k-2]=-1;
 FOR(a,na){const D*p=C+3*act[a];own[a]=rowat[touch[act[a]]];lever(p[0]-o[0],p[1]-o[1],p[2]-o[2],grab[a]);}
}
/* v += A' y for every sole: how rows y weigh on the forces. */
static void onto(const D*y,D*v){
 D s[MR/3+2][6];I k=nr/3-2;
 for(I b=k;b>=0;b--){
  const D*l=y+3*b,*h=hook[b],*u=b==k?0:s[next_[b]];
  FOR(i,3){s[b][i]=l[i]+(u?u[i]:0);s[b][3+i]=h[i]*l[0]+h[3+i]*l[1]+h[6+i]*l[2]+(u?u[3+i]:l[3+i]);}
 }
 FOR(a,na){const D*g_=grab[a],*u=s[own[a]];FOR(i,3)v[3*a+i]+=g_[i]*u[0]+g_[3+i]*u[1]+g_[6+i]*u[2]-u[3+i];}
}
/* Slopes of the forces, then 1/P with its factor, then u = 1/factor A 1/L b. Returns 0 if it fails, and 2 if close is
   given and the forces are as good as they get. gain: what the full step would bring, twice. */
static D gain;
static I balance(const D*F,I t,D W,D close){
 I k=nr/3,top_=k-2;static D Q[MR/3+2][9],N[MR/3+2][9],K[MR/3+2][9],w[MR/3+2][6];D v[MF];
 static D w3[MR/3+2][6];
 FOR(b,k){weigh(rowj[b],W,b==k-1);FOR(i,6)w3[b][i]=hold[i];FOR(i,3)lb[3*b+i]=hold[6+i];}
 FOR(a,na){D L[9];cone(F+3*(t*nc+act[a]),L,bf+3*a);FOR(i,3)L[4*i]+=1e-7;invert3(L,lam[a]);}
 onto(lb,bf);gain=0;
 FOR(a,na){const D*b=bf+3*a,*l=lam[a];D*x=v+3*a;FOR(i,3)x[i]=l[3*i]*b[0]+l[3*i+1]*b[1]+l[3*i+2]*b[2];gain+=x[0]*b[0]+x[1]*b[1]+x[2]*b[2];}
 if(gain<close)return 2;
 FOR(b,k-1){clear(Q[b],9);clear(N[b],9);clear(K[b],9);clear(w[b],6);}
 FOR(a,na){
  const D*g_=grab[a],*l=lam[a],*x=v+3*a;D*q=Q[own[a]],*n_=N[own[a]],*k_=K[own[a]],*o=w[own[a]],m[9];times(g_,l,m);
  FOR(i,9){q[i]+=l[i];n_[i]+=m[i];}FOR(i,3)FOR(j,3)k_[3*i+j]+=m[3*i]*g_[3*j]+m[3*i+1]*g_[3*j+1]+m[3*i+2]*g_[3*j+2];
  FOR(i,3){o[i]+=g_[3*i]*x[0]+g_[3*i+1]*x[1]+g_[3*i+2]*x[2];o[3+i]-=x[i];}
 }
 FOR(i,nr){skip[i]=3*(i/3);FOR(j,i+1)M_[i*MR+j]=0;}
 FOR(b,k-1){
  const D*h=hook[b];D T1[9],T2[9];
  /* what reaches this joint, turned into its own columns: K - N h' and Q h' - N' */
  FOR(i,3)FOR(j,3){D x=0,y=0;FOR(l,3){x+=N[b][3*i+l]*h[3*j+l];y+=Q[b][3*i+l]*h[3*j+l];}T1[3*i+j]=K[b][3*i+j]-x;T2[3*i+j]=y-N[b][3*j+i];}
  for(I r=b;r>=0;r=next_[r]){
   const D*g_=hook[r];FOR(i,3){D*m=M_+(3*r+i)*MR+3*b;FOR(j,3)m[j]+=T1[3*i+j]+g_[3*i]*T2[j]+g_[3*i+1]*T2[3+j]+g_[3*i+2]*T2[6+j];if(skip[3*b]<skip[3*r+i])skip[3*r+i]=skip[3*b];}
  }
  FOR(i,3){D*m=M_+(3*(k-1)+i)*MR+3*b;FOR(j,3)m[j]+=T2[3*i+j];if(skip[3*b]<skip[3*(k-1)+i])skip[3*(k-1)+i]=skip[3*b];}
  FOR(i,3)uu[3*b+i]=w[b][i]+h[3*i]*w[b][3]+h[3*i+1]*w[b][4]+h[3*i+2]*w[b][5];
  I u=next_[b];
  if(u>=0){FOR(i,9){Q[u][i]+=Q[b][i];N[u][i]+=N[b][i];K[u][i]+=K[b][i];}FOR(i,6)w[u][i]+=w[b][i];}
 }
 FOR(i,3){uu[3*(k-1)+i]=w[top_][3+i];FOR(j,i+1)M_[(3*(k-1)+i)*MR+3*(k-1)+j]+=Q[top_][3*i+j];}
 FOR(b,k){D f[9]={w3[b][0],w3[b][1],w3[b][2],w3[b][1],w3[b][3],w3[b][4],w3[b][2],w3[b][4],w3[b][5]};invert3(f,wi);FOR(i,3)FOR(j,i+1)M_[(3*b+i)*MR+3*b+j]+=wi[3*i+j];}
 FOR(i,nr){
  D*x=M_+i*MR;
  for(I j=skip[i];j<=i;j++){
   const D*y=M_+j*MR;I l=skip[i]>skip[j]?skip[i]:skip[j];V s=ALL(0);for(;l+2<=j;l+=2)s=MADD(LOAD(x+l),LOAD(y+l),s);D e=x[j]-SUM(s);if(l<j)e-=x[l]*y[l];
   if(i==j){if(!(e>0))return 0;x[i]=root(e);}else x[j]=e/y[j];
  }
  D e=uu[i];for(I l=skip[i];l<i;l++)e-=x[l]*uu[l];uu[i]=e/x[i];gain-=uu[i]*uu[i];
 }
 return 1;
}
/* From rows y, already divided by the factor L of 1/P, to forces: -1/L (scale b + A' 1/factor' y). y is used up. */
static void forces(const D*L,I w,const I*skips,D*y,D scale,const D*b,const D*inv,D*out){
 for(I i=nr-1;i>=0;i--){D v=y[i]/=L[i*w+i];for(I l=skips[i];l<i;l++)y[l]-=L[i*w+l]*v;}
 D v[MF];FOR(i,3*na)v[i]=scale*b[i];onto(y,v);
 FOR(a,na){const D*l=inv+9*a,*x=v+3*a;FOR(i,3)out[3*a+i]=-(l[3*i]*x[0]+l[3*i+1]*x[1]+l[3*i+2]*x[2]);}
}

/* ---- the best forces for a given pose: a small convex problem in every frame, solved to the end */
static D need0[3],effort0[3*MJ],dneed[3],deffort[3*MJ],part[MF];
static D slope_at(D u,const D*F,I t,D W){
 D e=0;FOR(i,3)e+=W*((need0[i]+u*dneed[i])*dneed[i]+3*(effort0[i]+u*deffort[i])*deffort[i]);
 FOR(b,nr/3-2){
  I j=rowj[b];D s=gravity/limit[j],m=1e-8,v=0;
  for(I i=3*j;i<3*j+3;i++){D x=s*(effort0[i]+u*deffort[i]);m+=x*x;v+=x*s*deffort[i];}
  D size=root(m),extra=size>1?soft[STRAIN]*(size-1)/size:0;
  if(has_muscle&&muscle[6*j]!=0){
   const D*r=turned+9*j;e+=extra*v;
   FOR(i,3){D a=0,c=0;FOR(l,3){D p=s*r[3*l+i];a+=p*(effort0[3*j+l]+u*deffort[3*j+l]);c+=p*deffort[3*j+l];}e+=soft[EFFORT]*muscle[6*j+2*i+(a<0?1:0)]*a*c;}
  }else e+=(soft[EFFORT]*price[j]+extra)*v;
  if(aimed!=0){D held[3];outward(turned+9*j,aime+3*(now*nj+j),held);FOR(i,3)e+=aimed*s*s*(effort0[3*j+i]+u*deffort[3*j+i]-held[i])*deffort[3*j+i];}
 }
 D mu=soft[FRICTION];
 FOR(a,na){
  const D*f=F+3*(t*nc+act[a]),*p=part+3*a;D b=1-u,dx=p[0],dy=p[1],dz_=p[2],x=f[0]-b*dx,y=f[1]-b*dy,z=f[2]-b*dz_,h=root(x*x+z*z),slip=h-mu*y;
  e+=soft[EVEN]*(x*dx+y*dy+z*dz_);
  if(slip>0)e+=soft[PUSH]*(mu*h<=-y?(1+mu*mu)*(x*dx+y*dy+z*dz_):slip*((x*dx+z*dz_)/h-mu*dy));
 }
 return e*dt_;
}
static I settled;                                                /* for measuring: how many small steps it took */
API(settle) void settle(I trial,D W,I from,I to){
 State*s=trial?&T:&S;D*F=trial?F1:F0;
 for(I t=from;t<to;t++){
  I any=0;FOR(c,nc)any|=on[t*nc+c];if(!any)continue;
  soles(s,t);enter_frame(s,t);dynamics(s,F,t);
  FOR(it,60){
   settled++;
   if(balance(F,t,W,soft[CLOSE])!=1||gain<soft[CLOSE])break;
   D y[MR];FOR(i,nr)y[i]=-uu[i];forces(M_,MR,skip,y,1,bf,lam[0],part);
   FOR(i,3)need0[i]=need[i];copy(effort0,effort,3*nj);
   FOR(a,na)FOR(i,3)F[3*(t*nc+act[a])+i]+=part[3*a+i];
   dynamics(s,F,t);FOR(i,3)dneed[i]=need[i]-need0[i];FOR(i,3*nj)deffort[i]=effort[i]-effort0[i];
   D part_=1,hi=1,lo=0,high_=slope_at(1,F,t,W),low_=-gain;
   if(high_>1e-3*gain){
    FOR(k,12){
     part_=k%3==2?.5*(lo+hi):lo+(hi-lo)*most(.05,least(.95,-low_/(high_-low_)));
     D v=slope_at(part_,F,t,W);if(v>0){hi=part_;high_=v;}else{lo=part_;low_=v;}
     if(size_of(v)<1e-3*gain)break;
    }
    FOR(a,na)FOR(i,3)F[3*(t*nc+act[a])+i]-=(1-part_)*part[3*a+i];
    FOR(i,3)need[i]=need0[i]+part_*dneed[i];FOR(i,3*nj)effort[i]=effort0[i]+part_*deffort[i];
   }
  }
 }
}

/* ---- squares: H += G' G for rows of w numbers, upper half. Eight rows at a time, then four, two, one. */
static void squares(const D*G,I rows,I stride,I w,D*H,I hs){
 I r=0;
 for(;r+4<=rows;r+=4){
  const D*a=G+r*stride,*b=a+stride,*c=b+stride,*d=c+stride;
  FOR(i,w){
   I j=i&~1;D*h=H+i*hs;V x=ALL(a[i]),y=ALL(b[i]),z=ALL(c[i]),u=ALL(d[i]);
   for(;j+4<=w;j+=4){
    SAVE(h+j,MADD(u,LOAD(d+j),MADD(z,LOAD(c+j),MADD(y,LOAD(b+j),MADD(x,LOAD(a+j),LOAD(h+j))))));
    SAVE(h+j+2,MADD(u,LOAD(d+j+2),MADD(z,LOAD(c+j+2),MADD(y,LOAD(b+j+2),MADD(x,LOAD(a+j+2),LOAD(h+j+2))))));
   }
   for(;j<w;j+=2)SAVE(h+j,MADD(u,LOAD(d+j),MADD(z,LOAD(c+j),MADD(y,LOAD(b+j),MADD(x,LOAD(a+j),LOAD(h+j))))));
  }
 }
 for(;r<rows;r++){const D*a=G+r*stride;FOR(i,w){if(a[i]==0)continue;D*h=H+i*hs;V x=ALL(a[i]);for(I j=i&~1;j<w;j+=2)SAVE(h+j,MADD(x,LOAD(a+j),LOAD(h+j)));}}
}
static inline void add(D*to,const D*from,D by,I m){V x=ALL(by);I i=0;for(;i+2<=m;i+=2)SAVE(to+i,MADD(x,LOAD(from+i),LOAD(to+i)));for(;i<m;i++)to[i]+=by*from[i];}

/* ---- one frame of the big system */
/* Hf keeps for each frame what it squares with itself and the two frames after it. Three frames take turns. */
#define ROW(t,a) (Hf+(((t)%4)*nz+(a))*3*nz)
static D bq[3*MD],cq[2][3*MD],cc[3],cg[2],worthy,bneed[2][3],beffort[2][3*MJ],line[3*MD];static I used[3*MD],paced;
static D jac[2][MC][3*MD];                                      /* how the soles move with the unknowns, now and in the next frame */
static void tick(I t,D h,D p){gap[t]=h;mid[t]=.5*(h+p);al[t]=1/(h*p*gravity);fore[t]=2*p/(h+p);back[t]=2*h/(h+p);}
API(ticks) void ticks(void){FOR(t,n)tick(t,clock[t<n-2?t:n-2],clock[t>0?t-1:0]);}
/* How the cost of a frame, and what its joints lack, change with its own length and with the one before. */
static void nudge(I t,D W){
 D h=clock[t],p=clock[t-1],d=3e-6*h;
 FOR(k,2){
  tick(t,h+(1-k)*d,p+k*d);D up=.5*cost_at(&S,q0,F0,W,t);FOR(i,3)bneed[k][i]=need[i];copy(beffort[k],effort,3*nj);
  tick(t,h-(1-k)*d,p-k*d);D down=.5*cost_at(&S,q0,F0,W,t);FOR(i,3)bneed[k][i]=(bneed[k][i]-need[i])/(2*d);FOR(i,3*nj)beffort[k][i]=(beffort[k][i]-effort[i])/(2*d);
  cg[k]=(up-down)/(2*d);
 }
 tick(t,h,p);cc[0]=cc[1]=cc[2]=0;worthy=.5*cost_at(&S,q0,F0,W,t);
}
static inline void entry(I t,I i,I j,D v){                      /* i and j count over three poses, i no greater than j */
 I s=i/nz,r=j/nz;ROW(t-1+s,i-s*nz)[(r-s)*nz+j-r*nz]+=i==j?.5*v:v;
}
static void single(I t,I size,D r,D rh,D rp){
 if(rh!=0||rp!=0){FOR(a,size){cq[0][used[a]]+=line[a]*rh;cq[1][used[a]]+=line[a]*rp;}cc[0]+=rh*rh;cc[1]+=rh*rp;cc[2]+=rp*rp;}
 FOR(a,size){D x=line[a];I i=used[a];bq[i]+=x*r;FOR(b,a+1){I j=used[b];D v=x*line[b];if(j<=i)entry(t,j,i,v);else entry(t,i,j,v);}}
}
static D row[MD];
/* How a point fixed to joint j moves along (x,y,z) with each unknown of frame t. */
static void along(I t,I j,const D*p,D x,D y,D z,D scale){
 FOR(m,links[j]){
  I i=chain[j][m],k=first[i];const D*P=S.P+3*(t*nj+i);
  if(!i){if(into[0]>=0)row[into[0]]+=scale*x;if(into[1]>=0)row[into[1]]+=scale*y;if(into[2]>=0)row[into[2]]+=scale*z;k=3;}
  D ax=p[0]-P[0],ay=p[1]-P[1],az=p[2]-P[2],mx=ay*z-az*y,my=az*x-ax*z,mz=ax*y-ay*x;
  for(I end=first[i]+count[i];k<end;k++){I s=into[k];if(s<0)continue;const D*A=S.A+3*(t*nd+k);row[s]+=scale*sign[k]*(A[0]*mx+A[1]*my+A[2]*mz);}
 }
}
static I collect(I slice,I size){FOR(k,nz)if(row[k]!=0){line[size]=row[k];used[size++]=slice*nz+k;row[k]=0;}return size;}
/* All three directions at once, for a sole point, in the columns of its group. */
static void sole(I t,I c,D*J){
 I j=touch[c];Group*G=group+of[j];I d=G->d;const D*p=S.C+3*(t*nc+c);clear(J,3*d);
 FOR(m,links[j]){
  I i=chain[j][m],k=first[i];const D*P=S.P+3*(t*nj+i);
  if(!i){FOR(l,3)if(into[l]>=0)J[l*d+G->where[into[l]]]+=1;k=3;}
  D x=p[0]-P[0],y=p[1]-P[1],z=p[2]-P[2];
  for(I end=first[i]+count[i];k<end;k++){
   I s=into[k];if(s<0)continue;const D*A=S.A+3*(t*nd+k);D e=sign[k];I o=G->where[s];
   J[o]+=e*(A[1]*z-A[2]*y);J[d+o]+=e*(A[2]*x-A[0]*z);J[2*d+o]+=e*(A[0]*y-A[1]*x);
  }
 }
}

/* The rows of every joint: how what it must exert follows the unknowns of three poses. */
static void rows(I t){
 const D*P=S.P,*A=S.A,*C=S.MC_,*K0=S.K0,*K1=S.K1;D ahead=al[t]*fore[t],behind=al[t]*back[t],here=-2*al[t];
 FOR(b,groups)clear(group[b].G,group[b].rows*group[b].w);
 FOR(j,nj){
  Group*gr=group+of[j];I d=gr->d,w=gr->w;const I*where=gr->where;D*G=gr->G+row_of[j]*w,*G1=G+w,*G2=G1+w,*H=G2+w,*H1=H+w,*H2=H1+w;
  const D*o=j?P+3*(t*nj+j):C+3*t*nj;D ox=o[0],oy=o[1],oz=o[2],fx=need[0],fy=need[1],fz=need[2];
  FOR(i,nj){
   I deep=carries[i][j]?j:carries[j][i]?i:-1;if(deep<0)continue;
   I any=0;for(I k=first[i];k<first[i]+count[i];k++)any|=into[k]>=0;if(!any)continue;
   D mm=mass[deep];I own=deep==j&&j>0;const D*c0=C+3*(t*nj+deep);D cx=c0[0]-mm*ox,cy=c0[1]-mm*oy,cz=c0[2]-mm*oz;
   for(I s=-1;s<2;s++){
    I v=(t+s)*nj;const D*p=P+3*(v+i),*c=C+3*(v+deep),*K=s>0?K1+9*(t*nj+deep):s?K1+9*(v+deep):K0+9*(t*nj+deep);
    D px=p[0],py=p[1],pz=p[2],sx=c[0],sy=c[1],sz=c[2],f=s>0?ahead:s?behind:here;
    D k1=K[1],k2=K[2],k3=K[3],k5=K[5],k6=K[6],k7=K[7];if(s<0){k1=K[3];k2=K[6];k3=K[1];k5=K[7];k6=K[2];k7=K[5];}
    D w0=K[0]-ox*sx-cx*px,w4=K[4]-oy*sy-cy*py,w8=K[8]-oz*sz-cz*pz,w1=k1-ox*sy-cx*py,w2=k2-ox*sz-cx*pz,w3=k3-oy*sx-cy*px,w5=k5-oy*sz-cy*pz,w6=k6-oz*sx-cz*px,w7=k7-oz*sy-cz*py;
    D m0=f*(w4+w8),m1=-f*w3,m2=-f*w6,m3=-f*w1,m4=f*(w0+w8),m5=-f*w7,m6=-f*w2,m7=-f*w5,m8=f*(w0+w4);
    if(!s){                                                    /* the arm of today's forces turns as well */
     const D*q=moment+9*deep,*N=need+3*deep;D ux=own?ox:px,uy=own?oy:py,uz=own?oz:pz,ex=N[0],ey=N[1],ez=N[2],v0=q[0]-ux*ex,v4=q[4]-uy*ey,v8=q[8]-uz*ez;
     m0-=v4+v8;m1+=q[1]-ux*ey;m2+=q[2]-ux*ez;m3+=q[3]-uy*ex;m4-=v0+v8;m5+=q[5]-uy*ez;m6+=q[6]-uz*ex;m7+=q[7]-uz*ey;m8-=v0+v4;
    }
    D bx=sx-mm*px,by=sy-mm*py,bz=sz-mm*pz;I col=(s+1)*d,k=first[i];
    if(!i){                                                    /* the whole body in a straight line */
     D lx=f*cx,ly=f*cy,lz=f*cz;I z;
     if(j){
      if((z=into[0])>=0){z=col+where[z];G1[z]+=lz;G2[z]-=ly;}
      if((z=into[1])>=0){z=col+where[z];G[z]-=lz;G2[z]+=lx;}
      if((z=into[2])>=0){z=col+where[z];G[z]+=ly;G1[z]-=lx;}
     }else{if((z=into[0])>=0)H[col+where[z]]+=f;if((z=into[1])>=0)H1[col+where[z]]+=f;if((z=into[2])>=0)H2[col+where[z]]+=f;}
     k=3;
    }
    for(I end=first[i]+count[i];k<end;k++){
     I z=into[k];if(z<0)continue;
     const D*a=A+3*((t+s)*nd+k);D e=sign[k],ax=e*a[0],ay=e*a[1],az=e*a[2],gx=m0*ax+m1*ay+m2*az,gy=m3*ax+m4*ay+m5*az,gz=m6*ax+m7*ay+m8*az;z=col+where[z];
     if(!j){
      D mx=ay*bz-az*by,my=az*bx-ax*bz,mz=ax*by-ay*bx;H[z]+=f*mx;H1[z]+=f*my;H2[z]+=f*mz;     /* how the mass centre moves */
      if(!s){gx-=my*fz-mz*fy;gy-=mz*fx-mx*fz;gz-=mx*fy-my*fx;}
     }
     G[z]+=gx;G1[z]+=gy;G2[z]+=gz;
    }
   }
  }
  if(j&&(aimed!=0||(has_muscle&&muscle[6*j]!=0))){             /* measured in the frame of the joint, which turns */
   D x=effort[3*j],y=effort[3*j+1],z=effort[3*j+2];
   FOR(m,links[j]){
    I i=chain[j][m];
    for(I k=first[i]+(i?0:3);k<first[i]+count[i];k++){I u=into[k];if(u<0)continue;const D*a=A+3*(t*nd+k);D e=sign[k],ax=e*a[0],ay=e*a[1],az=e*a[2];I c=d+where[u];G[c]+=y*az-z*ay;G1[c]+=z*ax-x*az;G2[c]+=x*ay-y*ax;}
   }
  }
 }
}
/* A group's packed square to its place among the unknowns. c0: the pose at which its columns begin. */
static void scatter(I t,const Group*G,const D*H,I stride,I c0){
 I d=G->d;
 for(I s=c0,a=0;s<3;s++)FOR(i0,d){
  D*to=ROW(t-1+s,G->cols[i0]);const D*h=H+a*stride+a;to[G->cols[i0]]-=.5*h[0];a++;     /* only half of what lies on the diagonal */
  for(I r=s,i=i0;r<3;r++,i=0){D*o=to+(r-s)*nz;while(i<d){I l=G->run[i],b=0;D*x=o+G->cols[i];for(;b+2<=l;b+=2)SAVE(x+b,ADD(LOAD(x+b),LOAD(h+b)));if(b<l)x[b]+=h[b];h+=l;i+=l;}}
 }
}

static I failed;
static void frame(I t,D W){
 paced=nx>0&&(node[t]>=0||node[t-1]>=0);
 if(paced){nudge(t,W);clear(cq[0],tz);clear(cq[1],tz);}
 D h=gap[t];dynamics(&S,F0,t);enter_frame(&S,t);clear(bq,tz);rows(t);
 /* who bears load */
 I any=0;FOR(c,nc)any|=on[t*nc+c];
 na=nr=0;Keep*keep=kept+t;keep->na=0;
 if(any){soles(&S,t);if(!balance(F0,t,W,-1)){failed=1;return;}}
 U loaded[MJ];FOR(j,nj)loaded[j]=0;FOR(b,any?nr/3-2:0)loaded[rowj[b]]=1;
 D late[MR][2],bl[3*MD+2],omega=paced?1/(4*dt_):0,minus[3*MD];clear(minus,tz);
 FOR(i,nr)late[i][0]=late[i][1]=0;
 /* Slopes from the rows as they are, then every row is scaled so that its square counts once. */
 FOR(b,groups){
  Group*G=group+b;I w=G->w,m=3*G->d;clear(bl,w);
  FOR(e,G->members){
   I j=G->joints[e];
   FOR(pass,j?1:2){
    D*r=G->G+(row_of[j]+3*pass)*w;weigh(j,W,pass);FOR(i,3)add(bl,r+i*w,hold[6+i],w);
    if(any&&(!j||loaded[j]))continue;
    D c0=root(hold[0]),c1=hold[1]/c0,c2=hold[2]/c0,d1=root(hold[3]-c1*c1),d2=(hold[4]-c1*c2)/d1,f2=root(hold[5]-c2*c2-d2*d2);D*x=r,*y=r+w,*z=y+w;V a0=ALL(c0),a1=ALL(c1),a2=ALL(c2),b1=ALL(d1),b2=ALL(d2),e2=ALL(f2);
    for(I i=0;i<w;i+=2){V p=LOAD(x+i),q=LOAD(y+i),s=LOAD(z+i);SAVE(x+i,MADD(a2,s,MADD(a1,q,MUL(a0,p))));SAVE(y+i,MADD(b2,s,MUL(b1,q)));SAVE(z+i,MUL(e2,s));}
    if(paced){
     D e_[2][3];FOR(k,2){const D*v=pass?bneed[k]:beffort[k]+3*j;e_[k][0]=c0*v[0]+c1*v[1]+c2*v[2];e_[k][1]=d1*v[1]+d2*v[2];e_[k][2]=f2*v[2];}
     FOR(i,3){FOR(k,2){D v=e_[k][i];const D*g=r+i*w;FOR(a,m)cq[k][G->spot_[a]]+=v*g[a];}cc[0]+=e_[0][i]*e_[0][i];cc[1]+=e_[0][i]*e_[1][i];cc[2]+=e_[1][i]*e_[1][i];}
    }
   }
  }
  FOR(a,m)bq[G->spot_[a]]+=bl[a];
 }
 if(any){
  /* Rows between the floor and the hips: divide by the factor of 1/P, deepest first. A leg's columns are among the hips' own. */
  D tmp[3*MD+2];Group*before=0;
  FOR(b,nr/3){
   I j=rowj[b],pass=b==nr/3-1;Group*G=group+of[j];I w=G->w;
   if(G!=before){if(before)FOR(a,3*before->d)minus[before->spot_[a]]+=bl[a];clear(bl,w);before=G;}
   FOR(i,3){
    I r=3*b+i;D*x=G->G+(row_of[j]+3*pass+i)*w,*l=M_+r*MR,by=1/l[r];
    if(paced)FOR(k,2)late[r][k]=pass?bneed[k][i]:beffort[k][3*j+i];
    for(I o=skip[r];o<r;){
     I oj=rowj[o/3],op=o/3==nr/3-1;Group*Go=group+of[oj];
     if(Go==G){add(x,Go->G+(row_of[oj]+3*op+o%3)*w,-l[o],w);if(paced)FOR(k,2)late[r][k]-=l[o]*late[o][k];o++;continue;}
     /* a whole stretch of rows from another group, gathered first */
     clear(tmp,Go->w);I e=o;for(;e<r&&group+of[rowj[e/3]]==Go;e++){add(tmp,Go->G+(row_of[rowj[e/3]]+e%3)*Go->w,l[e],Go->w);if(paced)FOR(k,2)late[r][k]-=l[e]*late[e][k];}
     FOR(a,Go->d)G->inside[a]=G->where[Go->cols[a]];FOR(s,3)FOR(a,Go->d)x[s*G->d+G->inside[a]]-=tmp[s*Go->d+a];
     o=e;
    }
    V v=ALL(by);for(I a=0;a<w;a+=2)SAVE(x+a,MUL(v,LOAD(x+a)));if(paced)FOR(k,2)late[r][k]*=by;
    add(bl,x,uu[r],w);
    if(paced){FOR(k,2){D v2=late[r][k];FOR(a,3*G->d)cq[k][G->spot_[a]]+=v2*x[a];}cc[0]+=late[r][0]*late[r][0];cc[1]+=late[r][0]*late[r][1];cc[2]+=late[r][1]*late[r][1];}
   }
  }
  if(before)FOR(a,3*before->d)minus[before->spot_[a]]+=bl[a];
  /* What follow() needs later. */
  keep->nr=nr;keep->na=na;FOR(b,nr/3)keep->joint[b]=rowj[b];FOR(i,nr)keep->start_[i]=skip[i];
  D*k=keepG+(long)t*keep_size;keep->L=k;FOR(i,nr)for(I o=skip[i];o<=i;o++)k[i*nr+o]=M_[i*MR+o];k+=nr*nr;keep->u=k;copy(k,uu,nr);k+=nr;keep->bf=k;copy(k,bf,3*na);k+=3*na;
  keep->inv=k;copy(k,lam[0],9*na);k+=9*na;keep->ce=k;FOR(i,nr){k[2*i]=late[i][0];k[2*i+1]=late[i][1];}k+=2*nr;keep->G=k;
  FOR(b,nr/3){I j=rowj[b],pass=b==nr/3-1;Group*G=group+of[j];copy(k,G->G+(row_of[j]+3*pass)*G->w,3*G->w);k+=3*G->w;}
 }
 /* The wish for speed joins the rows of the hips: two more. */
 Group*G0=group+of[0];I w0=G0->w,d0=G0->d,extra=0;
 if(has_wish&&wishw[t]!=0){
  D sw=root(wishw[t]/h);
  FOR(k,2){
   D*x=G0->G+(6+k)*w0;clear(x,w0);
   /* the mass centre, now and in the next frame */
   FOR(i,nj){
    D mm=mass[i];I k1=first[i];
    FOR(s,2){
     const D*p=S.P+3*((t+s)*nj+i),*c=S.MC_+3*((t+s)*nj+i);D by=s?sw:-sw,bx=c[0]-mm*p[0],byy=c[1]-mm*p[1],bz=c[2]-mm*p[2];I kk=k1;
     if(!i){I z=into[2*k];if(z>=0)x[(1+s)*d0+G0->where[z]]+=by;kk=3;}
     for(I end=first[i]+count[i];kk<end;kk++){I z=into[kk];if(z<0)continue;const D*a=S.A+3*((t+s)*nd+kk);D v=k?a[0]*byy-a[1]*bx:a[1]*bz-a[2]*byy;x[(1+s)*d0+G0->where[z]]+=by*sign[kk]*v;}
    }
   }
   const D*c=S.MC_+3*t*nj+2*k;D r=sw*(c[3*nj]-c[0]-wishv[2*t+k]*h),r0=r/(4*dt_),rh=paced?-r/(2*h)-sw*wishv[2*t+k]-r0:0,rp=paced?-r0:0;
   FOR(a,3*d0){I o=G0->spot_[a];bq[o]+=r*x[a];if(paced){cq[0][o]+=rh*x[a];cq[1][o]+=rp*x[a];}}
   if(paced){cc[0]+=rh*rh;cc[1]+=rh*rp;cc[2]+=rp*rp;}
  }
  extra=2;
 }
 /* Squares of all rows. The hips feel every unknown, so theirs go straight to their place. */
 FOR(b,groups){
  Group*G=group+b;I m=3*G->d,w=G->w;clear(square,(m)*(w));
  squares(G->G,b==of[0]?6+extra:G->rows,w,m,square,w);scatter(t,G,square,w,0);
 }
 /* Soles: rest on the floor, stay put. One about to land minds moving along the floor. */
 D(*J0)[3*MD]=jac[t&1],(*J1)[3*MD]=jac[(t+1)&1];
 if(t==1)FOR(c,nc)sole(1,c,J0[c]);
 FOR(c,nc)sole(t+1,c,J1[c]);
 FOR(b,groups){
  Group*G=group+b;I d=G->d,w=(2*d+1)&~1,m=0;
  FOR(c,nc){
   if(of[touch[c]]!=b)continue;
   I i=t*nc+c,down=on[i];const D*C=S.C+3*i,*Cn=C+3*nc,*Ja=J0[c],*Jb=J1[c];D up=C[1]-level[i];
   if(down||up<0){D s=root(soft[FLOOR]*dt_),*x=pack+m++*w;clear(x,w);FOR(a,d)x[a]=s*Ja[d+a];FOR(a,d)bq[nz+G->cols[a]]+=s*up*x[a];}
   I firm=down&&on[i+nc];D mind=firm?soft[GRIP]:!down&&has_brake?brake[i]:0;
   if(mind!=0)for(I l=0;l<3;l+=firm?1:2){
    D s=root(mind/h),*x=pack+m++*w,r=s*(Cn[l]-C[l]),r0=r/(4*dt_);if(w>2*d)x[2*d]=0;
    FOR(a,d){x[a]=-s*Ja[l*d+a];x[d+a]=s*Jb[l*d+a];}
    FOR(a,d){bq[nz+G->cols[a]]+=r*x[a];bq[2*nz+G->cols[a]]+=r*x[d+a];}
    if(paced){D rh=-r/(2*h)-r0,rp=-r0;FOR(a,2*d){I o=G->spot_[d+a];cq[0][o]+=rh*x[a];cq[1][o]+=rp*x[a];}cc[0]+=rh*rh;cc[1]+=rh*rp;cc[2]+=rp*rp;}
   }
  }
  if(m){clear(square,2*d*w);squares(pack,m,w,2*d,square,w);scatter(t,G,square,w,1);}
 }
 FOR(j,nj){const D*p=S.P+3*(t*nj+j);D up=hover[j]-p[1];if(up>0){D s=root(soft[CLEAR]*dt_);along(t,j,p,0,-1,0,s);single(t,collect(1,0),s*up,0,0);}}
 limbs(&S,t);
 FOR(e,np){
  I i=pairs[2*e],k=pairs[2*e+1];D deep=overlap(e);if(deep<=0)continue;
  D x=X[0]-Y[0],y=X[1]-Y[1],z=X[2]-Y[2],s=root(soft[APART]*dt_),d=s/root(x*x+y*y+z*z+1e-8);
  along(t,limbj[i],X,x,y,z,-d);along(t,limbj[k],Y,x,y,z,d);single(t,collect(1,0),s*deep,0,0);
 }
 FOR(e,holds){
  D w=holdw[e*n+t];if(w==0)continue;I a=holdj[2*e],b=holdj[2*e+1];
  at(&S,t,a,holdo+6*e,X);at(&S,t,b,holdo+6*e+3,Y);D s=root(w*dt_);
  FOR(l,3){along(t,a,X,l==0,l==1,l==2,s);along(t,b,Y,l==0,l==1,l==2,-s);single(t,collect(1,0),s*(X[l]-Y[l]),0,0);}
 }
 FOR(e,ties){
  D w=tiew[e*n+t];if(w==0)continue;I a=tiej[2*e],b=tiej[2*e+1];D s=root(w*dt_),by=tieby[e*n+t];
  if(into[a]>=0)row[into[a]]+=s*sign[a];if(into[b]>=0)row[into[b]]-=s*by*sign[b];
  single(t,collect(1,0),s*(q0[t*nd+a]-by*q0[t*nd+b]-tiebase[e*n+t]),0,0);
 }
 /* Each unknown on its own: range, rest, key poses, stillness, ease and top speed. */
 D calm=still[t]*still[t]/h,ag=al[t]*gravity,ease=has_clock?soft[EASE]*dt_*ag*ag:soft[EASE]/(dt_*dt_*dt_),up=fore[t],un=back[t];
 FOR(k,nd){
  I z=into[k],o=t*nd+k;if(z<0)continue;
  D v=q0[o],u=q0[o+nd]-v,a=up*u-un*v+un*q0[o-nd],s=sign[k],d=restw[k]*dt_+keyw[o],b=restw[k]*dt_*(v-rest[k])+keyw[o]*(v-key[o]);
  if(v>high[k]){d+=soft[RANGE]*dt_;b+=soft[RANGE]*dt_*(v-high[k]);}else if(v<low[k]){d+=soft[RANGE]*dt_;b+=soft[RANGE]*dt_*(v-low[k]);}
  D rush=size_of(u)-fast[k]*h,slow=rush>0?soft[RUSH]/h:0,hush=calm+slow,pull=calm*u+(rush>0?slow*(u>0?rush:-rush):0);
  D*r0=ROW(t-1,z)+z,*r1=ROW(t,z)+z,*r2=ROW(t+1,z)+z;
  r1[0]+=.5*(d+hush+4*ease);r2[0]+=.5*(hush+ease*up*up);r0[0]+=.5*ease*un*un;
  r1[nz]-=hush+2*ease*up;r0[nz]-=2*ease*un;r0[2*nz]+=ease*up*un;
  bq[nz+z]+=s*(b-pull-2*ease*a);bq[2*nz+z]+=s*(pull+ease*up*a);bq[z]+=s*ease*un*a;
 }
 if(paced){
  /* The rest of the two extra columns and their corner: weights that grow with time, and the hand on acceleration. */
  D hh=clock[t],p=clock[t-1],s=hh+p,w=omega,e=soft[EASE]*dt_;
  FOR(k,2)FOR(i,tz)cq[k][i]+=w*bq[i]-w*minus[i];
  cc[0]+=2*w*cg[0]-2*w*w*worthy;cc[1]+=w*(cg[0]+cg[1])-2*w*w*worthy;cc[2]+=2*w*cg[1]-2*w*w*worthy;
  D A0=2/(p*s),A1=-2/(hh*p),A2=2/(hh*s),by[2][3]={{-2/(p*s*s),2/(hh*hh*p),-2*(2*hh+p)/(hh*hh*s*s)},{-2*(hh+2*p)/(p*p*s*s),2/(hh*p*p),-2/(hh*s*s)}};
  FOR(k,nd){
   I z=into[k];if(z<0)continue;const D*o=q0+t*nd+k;D b[2];FOR(c,2)b[c]=by[c][0]*o[-nd]+by[c][1]*o[0]+by[c][2]*o[nd];
   FOR(c,2){D f=e*sign[k]*b[c];cq[c][z]+=f*A0;cq[c][nz+z]+=f*A1;cq[c][2*nz+z]+=f*A2;}
   cc[0]+=e*b[0]*b[0];cc[1]+=e*b[0]*b[1];cc[2]+=e*b[1]*b[1];
  }
  /* The forces, solved away from the clocks as well. */
  D bb=0;FOR(a,na){const D*b=bf+3*a,*l=lam[a];FOR(i,3)bb+=b[i]*(l[3*i]*b[0]+l[3*i+1]*b[1]+l[3*i+2]*b[2]);}
  D us=0,e0=0,e1=0;FOR(i,nr){us+=uu[i]*uu[i];e0+=uu[i]*late[i][0];e1+=uu[i]*late[i][1];}
  D rest_=bb-us;cg[0]-=e0+w*rest_;cg[1]-=e1+w*rest_;cc[0]-=2*w*e0+w*w*rest_;cc[1]-=w*(e0+e1)+w*w*rest_;cc[2]-=2*w*e1+w*w*rest_;
 }
 FOR(i,tz)bq[i]-=minus[i];
}

/* ---- from frames to control poses */
static void project(I t){                                        /* everything about frame t is in: hand it on */
 I s0=start[t],ends=start[t+2<n?t+2:n-1]+4,m=ends-s0;long zz=(long)nz*nz;
 FOR(r,m){
  D w[3];FOR(f,3){I i=t+f<n?s0+r-start[t+f]:-1;w[f]=i<0||i>3?0:weight[4*(t+f)+i];}
  D*o=half+r*zz;V a=ALL(w[0]),b=ALL(w[1]),c=ALL(w[2]);
  if(w[0]==0&&w[1]==0){FOR(z,nz){const D*h=ROW(t,z)+2*nz;D*x=o+z*nz;I i=0;for(;i+2<=nz;i+=2)SAVE(x+i,MUL(c,LOAD(h+i)));for(;i<nz;i++)x[i]=w[2]*h[i];}continue;}
  FOR(z,nz){
   const D*h=ROW(t,z),*h1=h+nz,*h2=h1+nz;D*x=o+z*nz;I i=0;
   for(;i+2<=nz;i+=2)SAVE(x+i,MADD(c,LOAD(h2+i),MADD(b,LOAD(h1+i),MUL(a,LOAD(h+i)))));
   for(;i<nz;i++)x[i]=w[0]*h[i]+w[1]*h1[i]+w[2]*h2[i];
  }
 }
 FOR(i,4){
  D w=weight[4*t+i];I p=s0+i;if(w==0)continue;
  FOR(r,m){
   I c=s0+r;const D*from=half+r*zz;
   if(c<=p){D*to=(p>=plain0&&p<plain1?B+(long)(p-lead)*nz*(reach+1)*nz:lower+(long)p*5*zz);I w5=p>=plain0&&p<plain1?(reach+1)*nz:5*nz,o=p>=plain0&&p<plain1?(c-p+reach)*nz:(c-p+4)*nz;if(o<0)continue;FOR(z,nz)add(to+(long)z*w5+o,from+z*nz,w,nz);}
   else add(upper+((long)p*4+c-p-1)*zz,from,w,nz*nz);
  }
 }
 FOR(z,nz)clear(ROW(t,z),3*nz);
}
static void hand(I t){                                           /* slopes and clocks of one frame */
 FOR(s,3)FOR(i,4){D w=weight[4*(t-1+s)+i];if(w!=0)add(gc+(start[t-1+s]+i)*nz,bq+s*nz,w,nz);}
 if(!paced)return;
 I k[4];D by[4];FOR(v,2){I e=node[t-v];D u=e<0?0:share[t-v],h=clock[t-v];k[2*v]=e<0?-1:seat[e];by[2*v]=h*(1-u);k[2*v+1]=e<0?-1:seat[e+1];by[2*v+1]=h*u;}
 FOR(a,4){
  if(k[a]<0||by[a]==0)continue;I v=a/2;cornerg[k[a]]+=by[a]*cg[v];
  FOR(b,4)if(k[b]>=0&&by[b]!=0)corner[k[a]*seats+k[b]]+=by[a]*by[b]*cc[v+b/2];
  FOR(s,3)FOR(i,4){D e=by[a]*weight[4*(t-1+s)+i];if(e!=0)add(dc+((long)k[a]*nk+start[t-1+s]+i)*nz,cq[v]+s*nz,e,nz);}
 }
}
API(begin) void begin(I free_){
 nx=free_; long w=(long)(reach+1)*nz;__builtin_memset(B,0,8UL*(unsigned long)(blocks*nz)*(unsigned long)w);clear(g,blocks*nz);clear(gc,nk*nz);
 __builtin_memset(lower,0,8UL*(unsigned long)nk*5*nz*nz);__builtin_memset(upper,0,8UL*(unsigned long)nk*4*nz*nz);
 clear(Hf,4*nz*3*nz);clear(corner,seats*seats);clear(cornerg,seats);clear(dc,seats*nk*nz);clear(border,seats*blocks*nz);failed=0;
}
API(assemble) I assemble(D W,I from,I to){for(I t=from;t<to;t++){frame(t,W);if(failed)return 0;hand(t);project(t-1);}return 1;}
static void enter(I i,I j,D v,I twice){if(i<j){I k=i;i=j;j=k;}I p=i/nz,q=j/nz;B[(long)i*(reach+1)*nz+(q-p+reach)*nz+j-q*nz]+=twice?2*v:v;}
API(finish) void finish(void){
 project(n-2);project(n-1);long zz=(long)nz*nz;I w5=(reach+1)*nz;
 FOR(p,nk)FOR(a,nz){I u=p*nz+a,i=home[u];if(i<0)continue;D s=sense[u];g[i]+=s*gc[u];FOR(k,seats)border[(long)k*blocks*nz+i]+=s*dc[(long)k*nk*nz+u];}
 FOR(p,nk){
  I own=p>=plain0&&p<plain1;
  for(I r=p-4<0?0:p-4;r<=p;r++){
   const D*l=lower+((long)p*5*nz)*nz+(r-p+4)*nz,*u=r<p?upper+((long)r*4+p-r-1)*zz:0;
   if(own){
    if(r<plain0||(r-p+reach)<0)continue;                          /* a pose that is given */
    D*to=B+(long)(p-lead)*nz*w5+(r-p+reach)*nz;
    if(r==p){FOR(a,nz){FOR(b,a)to[(long)a*w5+b]+=to[(long)b*w5+a];to[(long)a*w5+a]*=2;}}
    else for(I a0=0;a0<nz;a0+=8)for(I b=0;b<nz;b++){const D*x=u+b*nz;for(I a=a0;a<nz&&a<a0+8;a++)to[(long)a*w5+b]+=x[a];}
    continue;
   }
   FOR(a,nz){
    I x=p*nz+a,i=home[x];if(i<0)continue;D s=sense[x];
    FOR(b,r==p?a+1:nz){
     I y=r*nz+b,j=home[y];if(j<0)continue;
     D v=l[(long)a*5*nz+b]+(r==p?l[(long)b*5*nz+a]:u[(long)b*nz+a]);
     enter(i,j,s*sense[y]*v,i==j&&(r!=p||a!=b));
    }
   }
  }
 }
}

/* ---- the big system: a banded matrix, its factor, and what follows from it */
static inline void nine(const D*x,I w,const D*y,I wy,I from,I to,D*o){       /* three rows times three rows */
 const D*x1=x+w,*x2=x1+w,*y1=y+wy,*y2=y1+wy;V a=ALL(0),b=a,c=a,d=a,e=a,f=a,g_=a,h=a,i=a;I k=from;
 for(;k+2<=to;k+=2){V p=LOAD(x+k),q=LOAD(x1+k),r=LOAD(x2+k),s=LOAD(y+k),t=LOAD(y1+k),u=LOAD(y2+k);a=MADD(p,s,a);b=MADD(p,t,b);c=MADD(p,u,c);d=MADD(q,s,d);e=MADD(q,t,e);f=MADD(q,u,f);g_=MADD(r,s,g_);h=MADD(r,t,h);i=MADD(r,u,i);}
 o[0]=SUM(a);o[1]=SUM(b);o[2]=SUM(c);o[3]=SUM(d);o[4]=SUM(e);o[5]=SUM(f);o[6]=SUM(g_);o[7]=SUM(h);o[8]=SUM(i);
 if(k<to){D p=x[k],q=x1[k],r=x2[k],s=y[k],t=y1[k],u=y2[k];o[0]+=p*s;o[1]+=p*t;o[2]+=p*u;o[3]+=q*s;o[4]+=q*t;o[5]+=q*u;o[6]+=r*s;o[7]+=r*t;o[8]+=r*u;}
}
API(damp) void damp(D lambda){
 long w=(long)(reach+1)*nz;I m=blocks*nz;__builtin_memcpy(work,B,8UL*(unsigned long)m*(unsigned long)w);
 FOR(i,m){D*d=work+i*w+reach*nz+i%nz;*d+=lambda*(*d+1e-3);}
}
API(factor) I factor(I p){
 I w=(reach+1)*nz,q0_=p>reach?p-reach:0;D*R=work+(long)p*nz*w,o[9];
 for(I a=0;a<nz;a+=3){
  D*x=R+(long)a*w,*x1=x+w,*x2=x1+w;
  for(I q=q0_;q<=p;q++){
   I move=(p-q)*nz,own=(q-p+reach)*nz,from=(q0_-p+reach)*nz;D*Q=work+(long)q*nz*w;
   for(I b=0;b<(q<p?nz:a+1);b+=3){
    D*y=Q+(long)b*w+move,*y1=y+w,*y2=y1+w;I c=own+b;nine(x,w,y,w,from,c,o);
    D s00=x[c]-o[0],s01=x[c+1]-o[1],s02=x[c+2]-o[2],s10=x1[c]-o[3],s11=x1[c+1]-o[4],s12=x1[c+2]-o[5],s20=x2[c]-o[6],s21=x2[c+1]-o[7],s22=x2[c+2]-o[8];
    if(q<p||b<a){
     D d0=1/y[c],l10=y1[c],d1=1/y1[c+1],l20=y2[c],l21=y2[c+1],d2=1/y2[c+2];
     s00*=d0;s10*=d0;s20*=d0;s01=(s01-s00*l10)*d1;s11=(s11-s10*l10)*d1;s21=(s21-s20*l10)*d1;
     x[c]=s00;x1[c]=s10;x2[c]=s20;x[c+1]=s01;x1[c+1]=s11;x2[c+1]=s21;x[c+2]=(s02-s00*l20-s01*l21)*d2;x1[c+2]=(s12-s10*l20-s11*l21)*d2;x2[c+2]=(s22-s20*l20-s21*l21)*d2;
    }else{
     if(!(s00>0))return 0;s00=root(s00);s10/=s00;s20/=s00;s11-=s10*s10;if(!(s11>0))return 0;
     s11=root(s11);s21=(s21-s20*s10)/s11;s22-=s20*s20+s21*s21;if(!(s22>0))return 0;
     x[c]=s00;x1[c]=s10;x1[c+1]=s11;x2[c]=s20;x2[c+1]=s21;x2[c+2]=root(s22);
    }
   }
  }
 }
 return 1;
}
API(forward) void forward(D*x){
 I w=(reach+1)*nz;
 FOR(p,blocks)FOR(a,nz){
  const D*r=work+(long)(p*nz+a)*w,*v=x+(p-reach)*nz;I end=reach*nz+a,k=p<reach?(reach-p)*nz:0;V s=ALL(0),s1=s;
  for(;k+4<=end;k+=4){s=MADD(LOAD(r+k),LOAD(v+k),s);s1=MADD(LOAD(r+k+2),LOAD(v+k+2),s1);}
  D t=SUM(s)+SUM(s1);for(;k<end;k++)t+=r[k]*v[k];x[p*nz+a]=(x[p*nz+a]-t)/r[end];
 }
}
API(backward) void backward(D*x){
 I w=(reach+1)*nz;
 for(I p=blocks-1;p>=0;p--)for(I a=nz-1;a>=0;a--){
  const D*r=work+(long)(p*nz+a)*w;D*v=x+(p-reach)*nz;I end=reach*nz+a,k=p<reach?(reach-p)*nz:0;D t=x[p*nz+a]/=r[end];add(v+k,r+k,-t,end-k);
 }
}
/* How the forces of every frame follow a change of pose, dz, and of its length, dh. */
API(follow) void follow(void){
 clear(dF,3*n*nc);
 for(I t=1;t<n-1;t++){
  Keep*k=kept+t;if(!k->na)continue;
  /* the same soles as when the frame was assembled */
  soles(&S,t);I m=k->nr;D y[MR],scale=1,h0=nx?dh[t]:0,h1=nx?dh[t-1]:0;if(h0!=0||h1!=0)scale+=(h0+h1)/(4*mid[t]);
  const D*G=k->G,*z=dz+(t-1)*nz;D v[3*MD+2],out[MF];Group*before=0;
  FOR(b,m/3){
   Group*gr=group+of[k->joint[b]];I w=gr->w;if(gr!=before){FOR(a,3*gr->d)v[a]=z[gr->spot_[a]];if(w>3*gr->d)v[w-1]=0;before=gr;}
   FOR(i,3){V s=ALL(0);const D*r=G+i*w;for(I a=0;a<w;a+=2)s=MADD(LOAD(r+a),LOAD(v+a),s);I e=3*b+i;y[e]=SUM(s)+k->ce[2*e]*h0+k->ce[2*e+1]*h1-scale*k->u[e];}
   G+=3*w;
  }
  forces(k->L,m,k->start_,y,scale,k->bf,k->inv,out);
  FOR(a,na)FOR(i,3)dF[3*(t*nc+act[a])+i]=out[3*a+i];
 }
}
/* From control poses, of width numbers each, to frames. */
API(evaluate) void evaluate(const D*c,I width,D*out){
 FOR(t,n){const D*a=c+start[t]*width,*w=weight+4*t;D*o=out+t*width;FOR(k,width)o[k]=w[0]*a[k]+w[1]*a[width+k]+w[2]*a[2*width+k]+w[3]*a[3*width+k];}
}
API(swap) void swap(void){State s=S;S=T;T=s;D*p=q0;q0=q1;q1=p;p=F0;F0=F1;F1=p;}

/* ---- memory. kernel.js asks for the address of each array by its number, in this order */
API(known) void known(void){                                     /* once the body is written */
 FOR(a,nj)FOR(b,nj){I j=b;while(j>=0&&j!=a)j=parent[j];carries[a][b]=j>=0;}
 /* twice the distance of the middles at which two limbs cannot touch, squared */
 FOR(e,np){D r=1e-6;FOR(s,2){const D*l=limb+7*pairs[2*e+s];D x=l[3]-l[0],y=l[4]-l[1],z=l[5]-l[2];r+=root(x*x+y*y+z*z)+2*l[6];}apart_[e]=r*r;}
 FOR(j,nj){I m=0;for(I i=j;i>=0;i=parent[i])m++;links[j]=m;for(I i=j;i>=0;i=parent[i])chain[j][--m]=i;}
}
API(prepare) unsigned long prepare(I n_,I nk_,I nz_,I blocks_,I reach_,I holds_,I ties_,I seats_){
 n=n_;nk=nk_;nz=nz_;blocks=blocks_;reach=reach_;holds=holds_;ties=ties_;seats=seats_;tz=3*nz;top=((unsigned long)&__heap_base+15)&~15UL;
 ref=DS(9*n);level=DS(n*nc);rest=DS(nd);restw=DS(nd);key=DS(n*nd);keyw=DS(n*nd);still=DS(n);hover=DS(nj);brake=DS(n*nc);muscle=DS(6*nj);price=DS(nj);
 aimw=DS(n);aime=DS(3*n*nj);impulse=DS(3*n);wishv=DS(2*n);wishw=DS(n);gap=DS(n);mid=DS(n);al=DS(n);fore=DS(n);back=DS(n);weight=DS(4*n);
 holdw=DS(holds*n);holdo=DS(6*holds);tieby=DS(ties*n);tiebase=DS(ties*n);tiew=DS(ties*n);sign=DS(nd);sense=DS(nk*nz);share=DS(n);clock=DS(n);
 start=IS(n);into=IS(nd);home=IS(nk*nz);node=IS(n);seat=IS(MX);holdj=IS(2*holds);tiej=IS(2*ties);on=(U*)take(n*nc);
 q0=DS(n*nd);q1=DS(n*nd);F0=DS(3*n*nc);F1=DS(3*n*nc);g=DS(blocks*nz);step=DS(blocks*nz);border=DS(seats*blocks*nz);corner=DS(seats*seats);cornerg=DS(seats);
 dz=DS(n*nz);dF=DS(3*n*nc);dh=DS(n);S=state();T=state();
 kept=(Keep*)take((long)n*(long)sizeof(Keep));gc=DS(nk*nz);dc=DS(seats*nk*nz);Hf=DS(4*nz*3*nz);half=DS(5*nz*nz);pack=DS(4*MC*(2*nz+2));square=DS((3*nz+2)*(3*nz+2));
 upper=DS((long)nk*4*nz*nz);lower=DS((long)nk*5*nz*nz);B=DS((long)blocks*nz*(reach+1)*nz);work=DS((long)blocks*nz*(reach+1)*nz);
 return top;
}
API(address) void*address(I k){
 void*all[]={ref,level,rest,restw,key,keyw,still,hover,brake,muscle,price,aimw,aime,impulse,wishv,wishw,gap,mid,al,fore,back,weight,holdw,holdo,tieby,tiebase,tiew,sign,sense,share,clock,
  start,into,home,node,seat,holdj,tiej,on,q0,q1,F0,F1,g,step,border,corner,cornerg,dz,dF,dh,B,work,S.P,S.R,S.MC_,S.C};
 return all[k];
}
API(body) void*body(I k){
 void*all[]={parent,first,count,segj,touch,limbj,pairs,offset,stance,hinge,mass,limit,segm,segf,segs,spot,limb,low,high,fast,soft,&nj,&nd,&nc,&ns,&nl,&np};
 return all[k];
}
API(options) void options(D gravity_,I clock_,I brake_,I muscle_,I aim_,I wish_,I struck_,I at_,D x,D y,D z,I p0,I p1,I lead_){
 gravity=gravity_;has_clock=clock_;has_brake=brake_;has_muscle=muscle_;has_aim=aim_;has_wish=wish_;struck=struck_;struck_at=at_;strike[0]=x;strike[1]=y;strike[2]=z;plain0=p0;plain1=p1;lead=lead_;
}
/* Which unknowns each joint feels, once into is written. Returns the end of the memory in use. */
API(arrange) unsigned long arrange(void){
 groups=0;
 FOR(j,nj){
  U feels[MD];FOR(z,nz)feels[z]=0;FOR(i,nj)if(carries[i][j]||carries[j][i])for(I k=first[i];k<first[i]+count[i];k++)if(into[k]>=0)feels[into[k]]=1;
  I b=0;for(;b<groups;b++){if(b==of[0]&&j)continue;Group*G=group+b;I same=1,m=0;FOR(z,nz)if(feels[z]){if(m>=G->d||G->cols[m]!=z)same=0;m++;}if(same&&m==G->d)break;}
  Group*G=group+b;if(b==groups){groups++;G->d=0;G->members=0;G->rows=0;FOR(z,nz){G->where[z]=-1;if(feels[z]){G->where[z]=G->d;G->cols[G->d++]=z;}}G->w=(3*G->d+1)&~1;FOR(s,3)FOR(a,G->d)G->spot_[s*G->d+a]=s*nz+G->cols[a];for(I a=G->d-1,l=0;a>=0;a--){l=a+1<G->d&&G->cols[a+1]==G->cols[a]+1?l+1:1;G->run[a]=l;}}
  of[j]=b;row_of[j]=G->rows;G->rows+=j?3:8;G->joints[G->members++]=j;
 }
 FOR(b,groups)group[b].G=DS(group[b].rows*group[b].w);
 /* room for what follow() needs */
 I most_=0,rows_=6;FOR(j,nj){I bears=0;FOR(c,nc)bears|=carries[j][touch[c]];if(bears&&j){most_+=3*group[of[j]].w;rows_+=3;}}most_+=6*group[of[0]].w;
 keep_size=most_+rows_*rows_+3*rows_+12*nc;keepG=DS((long)n*keep_size);
 return top;
}
API(count_settled) I count_settled(void){I k=settled;settled=0;return k;}

/* ---- a layer of the small network in reflexes.js: y = W x + b, and the smooth corner behind it. An instance that does
   this solves nothing, and its memory from room() on belongs to the caller. */
API(room) void*room(void){return (void*)(((unsigned long)&__heap_base+15)&~15UL);}
API(layer) void layer(const float*W,const float*b,const float*x,float*y,I rows,I cols,I corner){
 FOR(i,rows){
  const float*w=W+(long)i*cols;V s0=wasm_f32x4_splat(0),s1=s0,s2=s0,s3=s0;I k=0;
#define MORE(s,o) s=wasm_f32x4_add(s,wasm_f32x4_mul(LOAD(w+k+o),LOAD(x+k+o)))
  for(;k+16<=cols;k+=16){MORE(s0,0);MORE(s1,4);MORE(s2,8);MORE(s3,12);}
  for(;k+4<=cols;k+=4)MORE(s0,0);
#undef MORE
  float a[4];SAVE(a,wasm_f32x4_add(wasm_f32x4_add(s0,s1),wasm_f32x4_add(s2,s3)));float v=a[0]+a[1]+a[2]+a[3]+b[i];
  for(;k<cols;k++)v+=w[k]*x[k];
  y[i]=corner?.5f*(v+__builtin_sqrtf(v*v+1)):v;
 }
}
