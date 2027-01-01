/* Standing, walking, running, and every way from one to the other. The body picks its own steps.
   Pure functions. No file, clock or network access.

   A steady step is solved once and goes on for ever: the next one is the same step in a mirror, further along.
   A bridge begins anywhere in one movement and ends in a steady one. Its last poses may slide along the floor, and each
   part of it runs on its own clock. Seconds and metres cost there what they cost in the steady state it leads to, so
   ways of different length can be compared, and the cheapest one is taken. */
'use strict';
const Steps=(()=>{
 const Engine=typeof Physics==='undefined'?require('./physics.js'):Physics,Recipes=typeof Moves==='undefined'?require('./moves.js'):Moves;
 const F64=n=>new Float64Array(n),rad=Math.PI/180,FAR=1e6,PART={heel:0,ball:1,toe:2};
 const N=24,KNOT=3,BLOCKS=N/KNOT,GRAVITY=9.81;          // frames to a step, and frames to a control pose
 // What the body is like. Strength in newton metres per kilogram, about each limb's own axes: one way, then the other.
 const NATURE={trunk:5,arms:.6,toes:.4,lift:.02,dive:1.3,halt:.8,brake:8,effort:2.44,ease:2.6e-5,swing:1,bend:2.2,keen:1,lean:5,look:.3,
  strength:{UpperLeg:[3,4.2,1.2,1.2,1.8,1.8],LowerLeg:[1,2.3,0,0,0,0],Foot:[1.95,.7,0,0,.7,.7]}};
 // Habits, which the laws leave open. How far each arm swings with the opposite leg and how it hangs, in degrees; how far
 // the knee of a free leg bends, at rest and more with every metre a second, and when: 1 is midway.
 const HABIT={stand:{swing:.5,arm:0,elbow:8,knee:[50,0],when:.7},walk:{swing:.75,arm:5,elbow:18,knee:[50,8],when:.62},run:{swing:.8,arm:12,elbow:85,knee:[62,12.8],when:.95}};
 // When heel, ball and toes meet and leave the floor, in frames after the landing.
 const ROLL={walk:{on:[0,4,5],off:[19,25,28]},run:{on:[0,1,3],off:[11,14,20]},stand:{on:[0,1,2],off:[22,26,28]}};
 const smooth=u=>u<=0?0:u>=1?1:u*u*(3-2*u),clamp=(v,a,b)=>Math.max(a,Math.min(b,v));

 function create(body,module){
  const moves=Recipes.create(body,module),{engine}=moves,{nd,nj,nc,first,count,soft}=engine,name=body.names,find=n=>name.indexOf(n);
  // One row of numbers as seen in a mirror: number k is sign[k] times number twin[k].
  const {twin:other}=engine.reduction(true),twin=new Int32Array(nd),sign=F64(nd);
  for(let j=0;j<nj;j++)for(let k=0;k<count[j];k++){const turn=j?k:k-3;twin[first[other(j)]+k]=first[j]+k;sign[first[other(j)]+k]=turn<0?(k?1:-1):turn?-1:1}
  const facing=body.contacts.map(c=>body.contacts.findIndex(d=>d.part===c.part&&d.joint===other(c.joint)&&Math.abs(d.offset[0]+c.offset[0])<1e-6));
  const run=it=>{let s;while(!(s=it.next()).done);return s.value};

  function nature(own={}){
   const all={...NATURE,...own},restW=F64(nd).fill(.03),clear=F64(nj).fill(.07),muscle=F64(6*nj),price=F64(nj).fill(1);
   restW.fill(0,0,3);restW.fill(all.trunk,3,6);
   name.forEach((s,j)=>{
    const w=/spine|chest|neck|head/.test(s)?all.trunk:/Shoulder|Hand/.test(s)?Math.max(.2,all.arms):/Arm/.test(s)?all.arms:0;if(w)restW.fill(w,first[j],first[j]+count[j]);
    if(/Foot|Toes/.test(s))clear[j]=-1;if(/Toes/.test(s))price[j]=all.toes;
    for(const w in all.strength)if(s.endsWith(w))all.strength[w].forEach((v,i)=>{muscle[6*j+(s.startsWith('left')&&i>1?i^1:i)]=v?(engine.limit[j]/v)**2:1e-4})
   });
   return {...all,restW,clear,muscle,price}
  }
  // habits: six numbers between -1 and 1 that differ from person to person.
  let own,small,ready;
  function become({habits,...v}={}){
   const same=ready&&!Object.keys(v).length&&String(habits||'')===String(small||'');soft.effort=(own=same?own:nature(v)).effort;soft.ease=own.ease;
   if(!same){small=habits;ready=new Map()}
  }

  // A fall is one time a foot comes down: when heel, ball and toes meet the floor, and when they leave it again.
  // Fall i lands at frame 1+iN. Even ones are the right foot's.
  const fall=(i,on,off=on)=>({i,right:i%2===0,on:on.on.map(v=>1+i*N+v),off:off.off.map(v=>1+i*N+v)});
  const stays=f=>({...f,off:[FAR,FAR,FAR]}),stood=f=>({...f,on:[-FAR,-FAR,-FAR]}),both=()=>[stays(stood(fall(0,ROLL.stand))),stays(stood(fall(1,ROLL.stand)))];
  // How far a foot is through its time in the air at frame u, from 0 to 1. Null while it is down.
  function free(mine,u,off,on){
   let a=FAR,b=-FAR;
   for(const f of mine){if(u>=on(f)&&u<off(f))return null;if(on(f)>u)a=Math.min(a,on(f));if(off(f)<=u)b=Math.max(b,off(f))}
   return (u-b+1)/(a-b+1)
  }
  // Where the floor is for each sole point: under a planted one, or a little higher while it swings, so that it clears the
  // floor. The smaller dive, the more a foot comes down from above. In its last frames before it lands it also brakes.
  function ground(n,zero,falls,dive){
   const on=new Uint8Array(n*nc),floor=F64(n*nc),brake=F64(n*nc);
   body.contacts.forEach((c,i)=>{
    const right=name[c.joint].startsWith('right'),k=PART[c.part],mine=falls.filter(f=>f.right===right);
    for(let t=0;t<n;t++){const x=free(mine,zero+t,f=>f.off[k],f=>f.on[k]);if(x===null)on[t*nc+i]=1;else floor[t*nc+i]=own.lift*Math.sin(Math.PI*x)**dive}
    for(const f of mine)for(let k1=1;k1<=3;k1++){const t=f.on[k]-k1-zero;if(t>=0&&t<n&&!on[t*nc+i])brake[t*nc+i]=own.brake/2**(k1-1)}
   });
   return {on,floor,brake}
  }
  // A leg and an arm swing forward with a negative first number.
  function ties(n,zero,falls,habit){
   const all=Array.from({length:n},(_,t)=>habit(zero+t)),of=f=>Float64Array.from(all,f),arm=F64(n).fill(own.swing),out=[];
   for(const side of ['left','right']){
    const mine=falls.filter(f=>f.right===(side==='right')),k=first[find(side+'LowerLeg')],opposite=first[find((side==='left'?'right':'left')+'UpperLeg')];
    out.push({a:k,b:k,by:F64(n),base:of(v=>v.knee*rad),w:of((v,t)=>{const x=free(mine,zero+t,f=>f.off[2],f=>f.on[0]);return x===null?0:own.bend*Math.sin(Math.PI*x**v.when)**2})});
    out.push({a:first[find(side+'UpperArm')],b:opposite,by:of(v=>v.swing),base:of(v=>v.arm*rad),w:arm},{a:first[find(side+'LowerArm')],b:opposite,by:of(v=>.5*v.swing),base:of(v=>-v.elbow*rad),w:arm})
   }
   return out
  }
  function habits(kind,speed){
   const {swing,arm,elbow,knee,when}=HABIT[kind],[a,b,c,d]=small||[0,0,0,0];
   return {swing:swing*(1+.3*a),arm:arm+4*b,elbow:elbow*(1+.2*c),knee:knee[0]+knee[1]*speed+4*d,when}
  }
  function base(n,dt,zero,falls,habit,dive=own.dive){
   const ref=F64(9*n);for(let t=0;t<n;t++)upright(ref,t,0);
   return {n,dt,gravity:GRAVITY,mirror:false,ref,...ground(n,zero,falls,dive),ties:ties(n,zero,falls,habit),rest:F64(nd),restW:own.restW,key:F64(n*nd),keyW:F64(n*nd),still:F64(n),clear:own.clear,holds:[],muscle:own.muscle,price:own.price}
  }
  // Upright and facing this way. Positive is to the right.
  function upright(ref,t,angle){const c=Math.cos(angle),s=Math.sin(angle);ref.set([c,0,s,0,1,0,-s,0,c],9*t)}

  // ---- the steady step: frames 1 to N, with a neighbour on either side
  const tall=(()=>{const {guess}=moves.plan({label:'',seconds:1,travel:{},holds:[],habits:[0,0,0,0,0,0],flights:[],poses:[{at:0,hold:true},{at:.9,hold:true}]});return guess[1]})();
  function* steady({kind,speed,step,roll},control,stages=[[30000,14]]){
   const n=N+2,falls=kind==='stand'?both():[-3,-2,-1,0,1,2].map(i=>fall(i,roll)),plan=base(n,step/N,0,falls,()=>habits(kind,speed)),shift=F64(nd),guess=F64(n*nd);
   shift[2]=speed*step;plan.loop={blocks:BLOCKS,twin,sign,shift};
   for(let t=0;t<n;t++){guess[t*nd+1]=tall;guess[t*nd+2]=speed*step/N*(t-1)}
   const r=yield* engine.solve(plan,guess,control?{control,stages}:{stages:[[1000,14],[30000,30]]});
   return {kind,speed,step,roll,plan,q:r.q,forces:r.forces,control:r.control,lacks:{force:r.force,twist:r.twist,slide:r.slide,dip:r.dip},rate:r.cost/step}
  }
  // A gait like one that is known, whose timing it takes over as it is. rough: only the floor forces are solved.
  function* like(kind,speed,{step,roll,control,worth},rough=false){
   return lasting(yield* steady({kind,speed,step,roll},control,rough?[[30000,0]]:[[1000,4],[30000,20]]),worth)
  }
  // The body picks its own timing: how long a step takes, and when heel, ball and toes come and go. It keeps every
  // change that makes the same speed cheaper.
  function* gait(kind,speed,start=null){
   if(kind==='stand')return lasting(yield* steady({kind,speed:0,step:.5,roll:ROLL.stand}));
   const S=2*N,at=(step,roll,control,stages)=>steady({kind,speed,step,roll},control,stages);
   const legal=({on,off})=>off[0]>=2&&on[1]>=0&&on[2]>=on[1]&&off[1]>=on[1]+3&&off[2]>=off[1]&&off[1]>=off[0]&&(kind==='walk'?off[2]>N&&off[2]<S-6:off[2]<=N-2&&off[2]>=5);
   let best=start?yield* at(start.step,start.roll,start.control,[[1000,6],[30000,20]]):yield* at(kind==='walk'?.52-.07*(speed-1.3):.37-.012*(speed-2.5),ROLL[kind]),width=start?.03:.08;
   for(let round=0;round<9;round++){
    let moved=false;
    for(const f of [1+width,1/(1+width)]){const g=yield* at(best.step*f,best.roll,best.control);if(g.rate<best.rate-1e-5){best=g;moved=true;break}}
    if(!moved)width*=.4;
    for(const [w,i] of [['off',0],['on',1],['off',1],['on',2],['off',2]])for(const d of [1,-1]){
     const roll={on:[...best.roll.on],off:[...best.roll.off]};roll[w][i]+=d;
     if(w==='off'&&i===2&&best.roll.off[1]>=best.roll.off[2]-1)roll.off[1]+=d;if(w==='on'&&i===1)roll.on[2]=Math.max(roll.on[2],roll.on[1]);
     if(!legal(roll))continue;
     const g=yield* at(best.step,roll,best.control);if(g.rate<best.rate*(1-1e-4)){best=g;moved=true;break}
    }
    if(!moved&&width<.01)break
   }
   return lasting(best)
  }
  // A steady step as something that goes on: its pose, floor forces and pace at any frame, before or after, and what its
  // joints exert, each in its own frame.
  // worth: what one more metre in the same time would cost.
  function lasting(g,worth=0){
   const {plan,control}=g,S=engine.state(plan.n),shift=plan.loop.shift,known=F64(3*nj*N),pace=F64(2*N),habit=habits(g.kind,g.speed),place=t=>{const w=Math.floor((t-1)/N);return [t-1-w*N,w%2]};
   engine.place(S,g.q,plan.ref);
   for(let t=1;t<=N;t++){engine.dynamics(S,plan,g.forces,t);engine.pull(S,t,known,3*nj*(t-1));for(let i=0;i<2;i++)pace[2*(t-1)+i]=(S.MC[3*(t+1)*nj+2*i]-S.MC[3*t*nj+2*i])/plan.dt}
   return {...g,worth,final:0,h:()=>g.step/N,habit:()=>habit,heading:()=>0,
    falls:(a,b)=>{if(g.kind==='stand')return both();const o=[];for(let i=Math.floor((a-1)/N)-2;1+i*N<=b;i++)o.push(fall(i,g.roll));return o},
    going:t=>{const [u,odd]=place(t);return [odd?-pace[2*u]:pace[2*u],pace[2*u+1]]},
    pose(p,out,o=0){
     const w=Math.floor(p/BLOCKS),from=(p-w*BLOCKS)*nd;
     for(let k=0;k<nd;k++)out[o+k]=(w%2?sign[k]*control[from+twin[k]]:control[from+k])+w*shift[k]
    },
    effort(t,out,o=0){
     const [u,odd]=place(t);
     for(let j=0;j<nj;j++){const i=3*(nj*u+(odd?other(j):j)),s=odd?-1:1;out[o+3*j]=known[i];out[o+3*j+1]=s*known[i+1];out[o+3*j+2]=s*known[i+2]}
    },
    force(t,out,o=0){
     const [u,odd]=place(t);
     for(let i=0;i<nc;i++){const k=3*((u+1)*nc+(odd?facing[i]:i));out[o+3*i]=(odd?-1:1)*g.forces[k];out[o+3*i+1]=g.forces[k+1];out[o+3*i+2]=g.forces[k+2]}
    }}
  }
  // The same movement somewhere else on the floor: turned about the origin, then moved.
  function placed(m,angle,x=0,z=0){
   const c=Math.cos(angle),s=Math.sin(angle),spin=(v,o)=>{const a=v[o],b=v[o+2];v[o]=c*a+s*b;v[o+2]=c*b-s*a};
   return {...m,place:{angle,x,z},final:m.final+angle,heading:t=>m.heading(t)+angle,going:t=>{const [a,b]=m.going(t);return [c*a+s*b,c*b-s*a]},
    pose(p,out,o=0){m.pose(p,out,o);spin(out,o);out[o]+=x;out[o+2]+=z},
    force(t,out,o=0){m.force(t,out,o);for(let i=0;i<nc;i++)spin(out,o+3*i)}}
  }

  // The same movement, with every frame called d later.
  const renamed=(m,d)=>({...m,hits:m.hits&&{...m.hits,zero:m.hits.zero+d},h:t=>m.h(t-d),habit:t=>m.habit(t-d),heading:t=>m.heading(t-d),going:t=>m.going(t-d),
   pose:(p,out,o)=>m.pose(p-d/KNOT,out,o),effort:(t,out,o)=>m.effort(t-d,out,o),force:(t,out,o)=>m.force(t-d,out,o)});
  // At rest means a steady stand. A bridge that leads to one is still on its way.
  const rests=m=>m.kind==='stand'&&m.to===undefined;
  // How fast the hips travel around a frame.
  function speedAt(m,t){const u=F64(nd),v=F64(nd);m.pose(t/KNOT-1,u);m.pose(t/KNOT+1,v);let s=0;for(let k=t-KNOT;k<t+KNOT;k++)s+=m.h(k);return Math.hypot(v[0]-u[0],v[2]-u[2])/s}

  // ---- the bridge
  /* a: the movement so far, a steady one or another bridge. b: the steady one it leads to. from: the frame at which
     anything changes. to: the frame from which it is b, somewhere on the floor. falls: every footfall that matters.
     turn: how much further right it faces in the end. push: {side, front, up, lasts, joint}, in metres a second for the
     whole body. delay: the seconds during which the muscles merely carry on. late: how many frames later those of a are
     called here. stages and enough: how hard to look, as solve()
     wants them. instinct: what fills in a better first guess, see reflexes.js. loose: the numbers of the body that may still
     move away from it, or else all of them. watch: hears of every step of solve() and may end it. answer: what solve()
     found for the very same bridge before, here or elsewhere. */
  function outline({a,b,from,to,turn=0,push=null,delay=.1,late=0}){
   if(late)a=renamed(a,late);
   const zero=from-KNOT,n=to+KNOT-zero+1,nk=(n-1)/KNOT+4,last=(to-zero)/KNOT,end=last*KNOT,final=a.final+turn,goal=placed(b,final);
   const wait=seconds=>{let t=KNOT;for(let s=0;s<seconds&&t<end-KNOT;t++)s+=a.h(from+t-KNOT);return t},soon=wait(push?delay:0);
   const share=(t,u=0,v=1)=>smooth(((t-zero-soon)/(end-soon)-u)/(v-u)),heading=t=>{const u=share(t,0,.9);return a.heading(t)*(1-u)+final*u};    // a may still be turning itself
   // What hits it from now on, in metres a second and the way it faces: this shove and what is left of the last one.
   const rest=[0,0,0],c=Math.cos(a.heading(from)),s=Math.sin(a.heading(from));if(a.hits)for(let i=3*(from-a.hits.zero);i<a.hits.impulse.length;i++)rest[i%3]+=GRAVITY*a.hits.impulse[i];
   const felt={side:(push?.side||0)+c*rest[0]-s*rest[2],front:(push?.front||0)+s*rest[0]+c*rest[2],up:(push?.up||0)+rest[1]};
   return {a,zero,n,nk,last,end,final,goal,soon,share,heading,felt:Math.hypot(felt.side,felt.front,felt.up)>1e-6?felt:null}
  }
  function* bridge({stages=[[1000,12,true],[30000,6,true],[30000,60]],enough=1e-4,instinct=null,loose=null,watch=null,...job},answer=null){
   const {b,from,to,falls,turn=0,push=null}=job,line=outline(job),{a,zero,n,nk,last,end,final,goal,soon,share,heading,felt}=line;
   const habit=t=>{const u=share(t),x=a.habit(t),y=b.habit(t),v={};for(const k in y)v[k]=x[k]+(y[k]-x[k])*u;return v};
   const plan=base(n,b.h(0),zero,falls,habit,b.kind==='stand'?own.halt:own.dive),given=F64(nk*nd);
   for(let t=0;t<n;t++)upright(plan.ref,t,heading(zero+t));
   for(let p=0;p<nk;p++)(p<last?a:goal).pose(p+zero/KNOT,given,p*nd);
   plan.ends={first:KNOT+1,last,base:given,free:[0,2],worth:[b.worth*Math.sin(final),b.worth*Math.cos(final)],rate:b.rate-b.worth*b.speed};
   // It leans into a new speed, a little for every metre a second still missing, and looks where it will go.
   const missing=clamp(own.lean*(b.speed-a.speed),-9,16)*rad,every=f=>Float64Array.from({length:n},(_,t)=>t<soon||t>=end?0:f(zero+t)),firm=F64(n).fill(2*own.trunk),habitual=(k,base)=>plan.ties.push({a:k,b:k,by:F64(n),base,w:firm});
   habitual(3,every(t=>missing*share(t,0,.25)*(1-share(t,.25))));
   if(turn){const ahead=every(t=>clamp(heading(t+own.look/b.h(t))-heading(t),-.9,.9));habitual(first[find('neck')]+1,ahead.map(v=>.45*v));habitual(first[find('head')]+1,ahead.map(v=>.55*v))}
   // Clocks: the logarithm of a frame's length runs straight from node to node. A stand has no pace of its own to keep.
   const parts=Math.max(1,Math.round((end-soon)/(N/2))),gap=(end-soon)/parts,pa=Math.log(a.h(from+soon-KNOT)),pb=Math.log(b.h(to)),lazy=rests(a)&&!push,idle=b.kind==='stand';
   const usual=Float64Array.from({length:parts+1},(_,i)=>pa+(pb-pa)*i/parts),pace=plan.pace={usual,x:usual,free:Uint8Array.from({length:parts+1},(_,i)=>i===0?lazy:i===parts?idle:1),
    node:new Int32Array(n),share:F64(n),length:F64(n),rate:plan.ends.rate,calm:.01};
   for(let t=0;t<n;t++){
    const u=(t+.5-soon)/gap,i=clamp(Math.floor(u),0,parts-1),kept=t<soon&&!lazy||t>=end&&!idle;
    pace.node[t]=kept?-1:i;pace.share[t]=clamp(u-i,0,1);pace.length[t]=t<end?a.h(zero+t):b.h(zero+t)
   }
   plan.clock=F64(n-1);
   // Every frame gets its share of the shove, however long it lasts in the end, so the whole of it is always the same.
   // Whoever changes their mind in the middle of one still gets the rest of it.
   const impulse=Float64Array.from({length:3*n},(_,i)=>a.hits?.impulse[i+3*(zero-a.hits.zero)]||0);
   if(push){
    const w=F64(n),lasts=push.lasts??.2,now=a.heading(from),c=Math.cos(now),s=Math.sin(now),side=push.side||0,front=push.front||0;let sum=0;
    for(let t=KNOT,at=0;at<lasts&&t<n-1;at+=a.h(zero+t++))sum+=w[t]=Math.sin(Math.PI*at/lasts)**2;
    for(let i=0;i<3*n;i++)impulse[i]+=[c*side+s*front,push.up||0,c*front-s*side][i%3]*w[(i-i%3)/3]/(sum*GRAVITY)
   }
   const joint=push?.joint||a.hits?.joint||'chest',hits=impulse.some(v=>v)?{zero,joint,impulse}:null;if(hits)plan.push={j:find(joint),o:[0,.08,0],impulse};
   if(push){const w=F64(n),e=F64(3*n*nj);for(let t=0;t<soon;t++){w[t]=30;a.effort(t+zero,e,3*t*nj)}plan.aim={w,e}}
   // Once it has noticed, it wants to go as fast as b does at the same point of the step, the way it faces.
   const v=F64(2*n),w=F64(n);for(let t=soon;t<n-1;t++){const [x,z]=b.going(zero+t),g=heading(zero+t),c=Math.cos(g),s=Math.sin(g);v[2*t]=c*x+s*z;v[2*t+1]=c*z-s*x;w[t]=own.keen*smooth((t-soon+1)/(N/2))}
   plan.wish={v,w};
   // First guess: a fades into b, and the pace with it.
   const c=F64(nk*nd),u0=F64(nd),u1=F64(nd),v0=F64(nd),v1=F64(nd);c.set(given.subarray(0,(KNOT+1)*nd));
   for(let p=KNOT+1;p<=last;p++){
    const u=smooth((p-KNOT)/(last-KNOT)),g=p+zero/KNOT;a.pose(g-1,u0);a.pose(g,u1);goal.pose(g-1,v0);goal.pose(g,v1);
    for(let k=0;k<nd;k++)c[p*nd+k]=k===0||k===2?c[(p-1)*nd+k]+(1-u)*(u1[k]-u0[k])+u*(v1[k]-v0[k]):(1-u)*u1[k]+u*v1[k]
   }
   if(instinct)instinct({...job,...line},c,pace);
   const S=engine.state(n),r=answer||(yield* engine.solve(plan,null,{control:c,stages,enough,loose,watch}));if(answer){plan.pace.x.set(r.pace);engine.dress(plan,r.pace)}
   engine.place(S,r.q,plan.ref);
   const known=F64(3*n*nj),moved=[0,2].map(k=>r.control[last*nd+k]-given[last*nd+k]),{clock:h}=plan,after=placed(b,final,...moved);
   for(let t=1;t<n-1;t++){engine.dynamics(S,plan,r.forces,t);engine.pull(S,t,known,3*nj*t)}
   // As something that goes on: a until its first frame, b after its last one.
   const local=t=>t>zero&&t<zero+n-1,then=t=>t<=zero?a:after;
   return {kind:b.kind,speed:b.speed,roll:b.roll,a,b,after,from,to,plan,q:r.q,forces:r.forces,control:r.control,lacks:{force:r.force,twist:r.twist,slide:r.slide,dip:r.dip},cost:r.cost,answer:r,push,felt,hits,final,
    falls:(p,q)=>[...falls.filter(f=>f.on[0]<=to),...(b.kind==='stand'?[]:b.falls(to+1,q).filter(f=>f.on[0]>to))],
    h:t=>t<zero?a.h(t):t<to?h[t-zero]:b.h(t),habit:t=>t<from?a.habit(t):t<to?habit(t):b.habit(t),heading:t=>t<zero?a.heading(t):t<to?heading(t):final,going:t=>after.going(t),
    pose(p,out,o=0){const i=p-zero/KNOT;if(i<0)a.pose(p,out,o);else if(i<=last)for(let k=0;k<nd;k++)out[o+k]=r.control[i*nd+k];else after.pose(p,out,o)},
    effort(t,out,o=0){if(local(t))for(let i=0;i<3*nj;i++)out[o+i]=known[3*nj*(t-zero)+i];else then(t).effort(t,out,o)},
    force(t,out,o=0){if(local(t))for(let i=0;i<3*nc;i++)out[o+i]=r.forces[3*nc*(t-zero)+i];else then(t).force(t,out,o)},
    shove(t,out){for(let i=0,k=t-zero;i<3;i++)out[i]=plan.push&&local(t)?2*plan.push.impulse[3*k+i]/(h[k]+h[k-1]):0;return plan.push}}
  }

  /* The same movement as plain numbers, without whatever came before it. A game that goes on for hours keeps only this.
     Frames from before its first one look like that one. */
  function brief(m){
   const {from,to,after,control,kind,final}=m,zero=from-KNOT,{n,clock,ends:{last}}=m.plan,turns=F64(n),habits=[],efforts=F64(3*nj*n),forces=F64(3*nc*n),past=m.falls(from-2*N,to);
   for(let t=0;t<n;t++){turns[t]=m.heading(zero+t);habits.push(m.habit(zero+t));m.effort(Math.max(zero+t,zero+1),efforts,3*nj*t);m.force(Math.max(zero+t,zero+1),forces,3*nc*t)}
   const row=(all,size,late)=>(t,out,o=0)=>{const i=Math.max(0,t-zero);if(i<n-1)for(let k=0;k<size;k++)out[o+k]=all[size*i+k];else late(t,out,o)};
   return {kind,speed:m.speed,roll:m.roll,from,to,after,final,lacks:m.lacks,cost:m.cost,control,clock,turns,last,hits:m.hits,
    falls:(p,q)=>[...past,...(kind==='stand'?[]:after.falls(to+1,q).filter(f=>f.on[0]>to))],
    h:t=>t<to?clock[Math.max(0,t-zero)]:after.h(t),habit:t=>t<to?habits[Math.max(0,t-zero)]:after.habit(t),going:t=>after.going(t),
    heading:t=>{if(t>=to)return final;const u=Math.max(0,t-zero),i=Math.floor(u);return turns[i]+(u-i)*(turns[i+1]-turns[i])},
    pose(p,out,o=0){const i=Math.max(0,p-zero/KNOT);if(i<=last)for(let k=0;k<nd;k++)out[o+k]=control[i*nd+k];else after.pose(p,out,o)},
    effort:row(efforts,3*nj,after.effort),force:row(forces,3*nc,after.force)}
  }

  // ---- ways to get there
  const knot=(t,up=Math.ceil)=>KNOT*up(t/KNOT-1e-9),mix=(p,q,u)=>p.map((v,i)=>Math.round(v+(q[i]-v)*u)),many=(k,s)=>k+' '+s+(k>1?'s':'');
  /* Every sensible way from movement a at frame from to the steady movement b, each a plan of footfalls. A walking body
     goes on left, right, left and has a choice only in the number of steps. With both feet down it can begin with either
     one. If it still moves then, late says by how many frames a way renames those of a to put its first step on the beat. */
  function ways(a,b,from,{turn=0,push=null,counts=null,leads=null}={}){
   const out=[],front=push?.front||0,side=push?.side||0,gain=b.speed-a.speed,far=Math.floor(Math.abs(turn)/1.9)+Math.floor(gain>0?gain/1.6:-gain/2.5);
   const still=rests(a),halts=!still&&a.kind==='stand',made=still?[]:a.falls(from-2*N,from+2*N);
   const tilt=front>Math.abs(side)?[0,2,3]:-front>Math.abs(side)?[3,0,0]:[0,0,1],sure={on:tilt,off:ROLL.stand.off};
   if(still||halts&&made.every(f=>f.on[2]<=from-KNOT)){
    const lead=leads||(Math.abs(side)>.01||turn||halts?[0,1]:[0]),say=(i,k)=>`${i?'left':'right'} foot first, ${many(k,'step')}`,add=w=>out.push(still?w:{...w,late:w.from-from});
    if(b.kind==='stand'){
     // Only a light shove leaves it standing, and backward hardly any, as the heel is so near. Then the leg that bears
     // more of the weight is not tried with more steps, so that there are never more than four ways.
     const light=push&&!turn&&Math.hypot(front<0?2.5*front:front,side)<.5;
     if(light)add({name:'stays where it is',from,to:from+knot(1.5*N+12),falls:both()});
     for(const i of lead)for(const k of counts||(light&&lead[1]&&i===+(side<0)?[2+far]:[2+far,3+far])){
      const falls=[stood(fall(i-2,sure)),stood(fall(i-1,sure)),...Array.from({length:k},(_,s)=>fall(i+s,sure))];
      falls.push(...falls.splice(-2).map(stays));
      add({name:say(i,k),lead:i,from:knot(1+i*N-N-6,Math.floor),to:knot(1+(i+k-1)*N+1.4*N),falls})
     }
     return out
    }
    for(const i of lead)for(const k of counts||[2+far,3+far])add({name:say(i,k),lead:i,from:knot(1+(i-2)*N+b.roll.off[0]-9,Math.floor),to:knot(1+(i+k-1)*N+.5*N),
     falls:[stood(fall(i-2,b.roll)),stood(fall(i-1,b.roll)),...Array.from({length:k+3},(_,s)=>fall(i+s,b.roll))]});
    return out
   }
   // next: the first landing after this moment. A foot that was to stay may have to leave after all, though not at once.
   const next=Math.floor((from-2)/N)+1,mine=halts?sure:a.roll,leaves=(f,roll)=>f.off[0]<FAR?f:{...f,off:fall(f.i,roll).off.map((v,i)=>Math.max(v,from+[6,9,11][i]))};
   const past=made.filter(f=>f.i<next).map(f=>leaves(f,b.kind==='stand'?mine:b.roll));
   for(const k of counts||(b.kind!=='stand'?[2,3,4]:far||halts?[1,2,3]:[2,3]).map(v=>v+far)){
    if(b.kind==='stand'){
     const falls=[...past,...Array.from({length:k},(_,s)=>{const f=halts&&made.find(f=>f.i===next+s&&f.on[0]<from+9),g=fall(next+s,mine);return f?{...g,on:f.on}:g})],two=falls.splice(-2);
     if(two[0].off[0]>from)out.push({name:'stands after '+many(k,'step'),from,to:knot(1+(next+k-1)*N+1.4*N),falls:[...falls,...two.map(stays)]});
     continue
    }
    const {roll}=b,to=from+k*N,at=u=>smooth((u-from-6)/(to-from-6)),falls=past.map(f=>{const g=fall(f.i,roll);return {...f,off:f.off.map((v,i)=>v<=from+6?v:Math.round(v+(g.off[i]-v)*at(v)))}});
    for(let i=next;i<next+k+4;i++){const t=1+i*N,made1=made.find(f=>f.i===i),old={on:made1?made1.on.map(v=>v-t):mine.on,off:mine.off};falls.push(fall(i,{on:mix(old.on,roll.on,at(t))},{off:mix(old.off,roll.off,at(t+old.off[2]))}))}
    out.push({name:many(k,'step'),from,to,falls})
   }
   return out
  }
  /* Solves every way to the end and takes the cheapest. tell hears about each. rough: a first guess of the middle one.
     team: answers that are kept, and others who share the work. heard(key) is an answer known already, tell(key, answer)
     passes one on, keep(key, begin) takes up work again that was dropped halfway. Whoever is alone solves the ways one
     by one. The others solve those that are mine(i), then wait. hint(job) has more to say to bridge() about a way, such as
     a better first guess. react: answers in place of all this within milliseconds, see reflexes.js. */
  function* choose(a,b,from,{turn=0,push=null,counts=null,leads=null,delay=.1,rough=false,tell=null,team=null,key='',hint=null,react=null}={}){
   const all=ways(a,b,from,{turn,push,counts,leads}),job={a,b,turn,push,delay},name=i=>key+':'+i,solved=(i,w)=>{const begin=()=>bridge({...job,...w,...hint&&hint({...job,...w})});return team?.keep?team.keep(name(i),begin):begin()};
   if(react&&!all.every((w,i)=>team?.heard(name(i))))return yield* react(a,b,from,{turn,push,delay,tell});
   if(rough&&(key[0]==='~'||!all.every((w,i)=>team?.heard(name(i))))){const w=all[all.length>>1];return {...yield* bridge({...job,...w,stages:[[30000,0]]}),name:w.name,lead:w.lead,tried:[]}}
   if(team?.mine)for(const [i,w] of all.entries())if(team.mine(i)&&!team.heard(name(i)))team.tell(name(i),(yield* solved(i,w)).answer);
   const tried=[];let best=null;
   for(const [i,w] of all.entries()){
    while(team?.mine&&!team.heard(name(i)))yield 'wait';
    const known=team?.heard(name(i)),r={...yield* known?bridge({...job,...w},known):solved(i,w),name:w.name,lead:w.lead};
    if(team&&!known)team.tell(name(i),r.answer);
    if(!best||r.cost<best.cost)best=r;
    tried.push({way:w.name,cost:r.cost});tried.sort((p,q)=>p.cost-q.cost);if(tell)tell(r,[...tried])
   }
   return {...best,tried}
  }

  // ---- orders, one after another
  /* Where a journey stands. m: the movement now, from frame at on. aim: the steady one it leads to. until: the frame at
     which the next order comes, or still: the seconds it has stood. parts: everything before m, as film() wants it.
     said: the orders so far, as far as they matter for what comes next. It begins with ~ after a mere first guess. */
  function* steadily(kind,speed,{gaits=null,rough=false}){
   if(ready.has([kind,speed,false].join()))rough=false;
   const id=[kind,speed,rough].join(),known=gaits&&gaits(kind,speed);
   if(!ready.has(id))ready.set(id,{...known?yield* like(kind,speed,known,rough):yield* gait(kind,speed),rough:rough&&!!known});
   return ready.get(id)
  }
  const wanted=o=>o.stand!==undefined?['stand',0]:o.walk?['walk',o.walk]:o.run?['run',o.run]:null,HALF=N/2;
  // The control pose closest to so many seconds after a frame, half a step later at least.
  function later(m,from,seconds){let t=from,s=0;while(s+.5*m.h(t)<seconds)s+=m.h(t++);return Math.max(from+HALF,knot(t,Math.round))}
  const guess=m=>m.rough?'~':'';
  function* begin(order,options={}){
   const to=wanted(order),m=yield* steadily(...to,options),{steps=3,stand=0,seconds}=order;
   return {parts:[],events:[],m,aim:m,at:HALF,until:seconds===undefined?knot(HALF+steps*N):later(m,HALF,seconds),still:seconds??stand,said:guess(m)+JSON.stringify([small,to])}
  }
  // On the way to a stand. The next order comes before the body has come to rest, or after it has stood for a while.
  function halt(s,r,from,{stand=.5,seconds}){
   let left=stand;if(seconds!==undefined){left=seconds;for(let t=from;t<r.to;t++)left-=r.h(t)}
   const until=left<0?later(r,from,seconds):FAR;
   return until<r.to?{...s,m:r,at:r.from,until,still:0}:{...s,parts:[...s.parts,[r,r.from,r.to]],m:r.after,at:0,until:0,still:Math.max(0,left)}
  }
  const before=s=>rests(s.m)?[s.m,0,N,s.still]:[s.m,s.at,s.until];
  function* advance(s,order,options={}){
   const {turn=0,shove=null,steps=3,seconds}=order,to=wanted(order),aim=to?yield* steadily(...to,options):s.aim,halts=aim.kind==='stand',{m,until}=s,still=rests(m);
   if(aim===s.aim&&!turn&&!shove)return still?{...s,still:s.still+(seconds??order.stand??0)}:halts?halt(s,m,until,order):{...s,until:seconds===undefined?knot(until+steps*N):later(m,until,seconds)};
   const said=(s.said[0]==='~'?'':guess(aim))+s.said+(still?'':'@'+until)+JSON.stringify([to,turn,shove]),a=m.after&&until-KNOT>m.to?m.after:!still&&m.kind==='stand'?{...m,speed:speedAt(m,until)}:m;
   const r=yield* choose(a,aim,still?0:until,{...options,key:said,turn:turn*rad,push:shove}),parts=[...s.parts,before(s)];
   const now={parts,events:[...s.events,{part:parts.length,order:options.order,way:r.name,tried:r.tried}],aim,said:r.tried.length&&!r.quick||said[0]==='~'?said:'~'+said};
   return halts?halt(now,r,r.from,order):{...now,m:r,at:r.from,until:seconds===undefined?knot(r.lead===undefined?until+steps*N:1+(r.lead+steps-1)*N+HALF):later(r,r.from,seconds),still:0}
  }
  const whole=s=>[...s.parts,rests(s.m)?before(s):[s.m,s.at,Math.max(s.until,s.m.to??0)]];
  /* From a recipe to a finished clip. Stops for breath every few milliseconds, so a page stays awake. show hears first
     about a rough version of everything, then about every better one. Each time it gets a function that makes the clip.
     rough: that first version only. With react, see reflexes.js, the first version is a lawful one already. */
  function* perform(recipe,{fps=60,gaits=null,show=null,rough=false,team=null,react=null}={}){
   const {orders}=recipe,clip=(s,parts=whole(s))=>film(parts,s.events,{fps,recipe}).clip,ahead={gaits,react,rough:!react,team:team&&{heard:team.heard}};
   become({habits:recipe.habits});
   const rest=function*(s,from){let e=s;for(let i=from;i<orders.length;i++)e=yield* advance(e,orders[i],{...ahead,order:i+1});return e};
   if(show||rough){const s=yield* rest(yield* begin(orders[0],ahead),1);if(rough)return clip(s);show(()=>clip(s))}
   let s=yield* begin(orders[0],{gaits});
   for(let i=1;i<orders.length;i++){
    const was=s;let best=Infinity;
    const tell=show&&((r,tried)=>{
     if(r.cost>=best)return;best=r.cost;
     const parts=[...was.parts,before(was)],events=[...was.events,{part:parts.length,order:i+1,way:r.name,tried}];
     show(()=>clip({events},[...parts,[r,r.from,r.to+(r.kind==='stand'?0:N)]]))
    });
    s=yield* advance(s,orders[i],{gaits,tell,team,order:i+1});
    if(show&&i<orders.length-1){const e=yield* rest(s,i+1);show(()=>clip(e))}
   }
   return clip(s)
  }

  // ---- from movements to a clip. parts: [movement, first frame, last frame, seconds if it stands still]
  function film(parts,events=[],{fps=60,recipe={label:'Steps'}}={}){
   const spans=parts.map(([m,from,to,seconds])=>{const h=t=>seconds===undefined?m.h(t):seconds/(to-from),at=F64(to-from+1);for(let t=from;t<to;t++)at[t-from+1]=at[t-from]+h(t);return {m,from,to,at,h,seconds:at.at(-1)}});
   const seconds=spans.reduce((s,p)=>s+p.seconds,0),n=Math.floor(seconds*fps+1e-6)+1,q=F64(n*nd),ref=F64(9*n),forces=F64(3*n*nc),f0=F64(3*nc),f1=F64(3*nc),row=F64(nd),shoves=[];let i=0,t0=0,shoving=null;
   for(let t=0;t<n;t++){
    while(i<spans.length-1&&t/fps-t0>=spans[i].seconds-1e-9)t0+=spans[i++].seconds;
    const {m,from,at,h}=spans[i],u0=t/fps-t0,mean=k=>.5*(h(from+k)+h(from+k-1));let k=0;while(k<at.length-2&&at[k+1]<=u0)k++;
    // Time runs through the frames as a smooth curve. Which moment between two frames is this?
    const d=at[k+1]-at[k],m0=mean(k),m1=mean(k+1),want=u0-at[k];let v=Math.max(0,want/d);
    for(let r=0;r<6;r++){const a=v*v,b=a*v;v-=(m0*(b-2*a+v)+d*(3*a-2*b)+m1*(b-a)-want)/(m0*(3*a-4*v+1)+d*6*(v-a)+m1*(3*a-2*v))}
    const s=from+k+v,p=Math.floor(s/KNOT+1e-9),u=s/KNOT-p,w=1-u;
    [w*w*w/6,(3*u*u*u-6*u*u+4)/6,(3*w*w*w-6*w*w+4)/6,u*u*u/6].forEach((g,e)=>{if(Math.abs(g)>1e-12){m.pose(p+e,row);for(let i=0;i<nd;i++)q[t*nd+i]+=g*row[i]}});
    upright(ref,t,m.heading(s));
    m.force(from+k,f0);m.force(from+k+1,f1);for(let i=0;i<3*nc;i++)forces[3*t*nc+i]=f0[i]+v*(f1[i]-f0[i]);
    const at0=m.shove?.(from+k,f0);
    if(at0){
     m.shove(from+k+1,f1);const f=[0,1,2].map(i=>f0[i]+v*(f1[i]-f0[i]));
     if(!f.some(v=>v))shoving=null;else{if(!shoving)shoves.push(shoving={from:t,where:at0,rows:[]});shoving.rows.push(f)}
    }else shoving=null
   }
   const lacks=k=>Math.max(...parts.map(p=>p[0].lacks[k])),tidy=v=>Math.round(v*1e4)/1e4,S=engine.state(n);engine.place(S,q,ref);
   const clip=moves.clip({n,dt:1/fps,ref,grip:[[0],[0]],at:[0],recipe},{q,forces,force:lacks('force'),twist:lacks('twist')}),start=k=>spans.slice(0,k).reduce((s,p)=>s+p.seconds,0);
   delete clip.move.gravity;if(!recipe.skill)clip.move.orders=recipe.orders;
   // What it chose, when, and what the other ways would have cost. Then every shove: its force, and where it struck.
   clip.move.chose=events.map(({part,order,way,tried})=>({order,at:tidy(start(part)),way,tried:tried.map(({way,cost})=>[way,tidy(cost)])}));
   clip.shoves=shoves.map(({from,where:{j,o},rows})=>({from,rows:rows.map((f,i)=>{
    const v=(from+i)*nj+j;return [...f,...[0,1,2].map(k=>S.P[3*v+k]+S.R[9*v+3*k]*o[0]+S.R[9*v+3*k+1]*o[1]+S.R[9*v+3*k+2]*o[2])].map(tidy)
   })}));
   return {q,ref,forces,clip}
  }
  become();
  return {engine,moves,twin,sign,become,like,gait,placed,outline,bridge,brief,ways,choose,steadily,speedAt,rests,begin,advance,film,perform,run}
 }

 // ---- skills: a few plain settings in, orders out. Settings are [least, most, usual, grain].
 const pace=v=>v<.3?{stand:.6}:v<=2.05?{walk:Math.max(.6,v)}:{run:v};                 // people, too, begin to run at about 2 m/s
 const skills={
  walk:{settings:{speed:[.6,2.2,1.3,.05],steps:[2,12,6,1],turn:[-180,180,0,15]},
   orders:({speed,steps,turn})=>[{stand:.3},{walk:speed,steps:turn?Math.ceil(steps/2):steps},...(turn?[{turn,steps:Math.floor(steps/2)+1}]:[]),{stand:.5}]},
  run:{settings:{speed:[1.8,5,3,.1],steps:[3,16,8,1],turn:[-90,90,0,15]},
   orders:({speed,steps,turn})=>[{stand:.3},{run:speed,steps:turn?Math.ceil(steps/2):steps},...(turn?[{turn,steps:Math.floor(steps/2)+1}]:[]),{stand:.5}]},
  shove:{settings:{speed:[0,4,1.3,.05],strength:[.1,1.4,1,.05],direction:[-180,180,0,15]},
   orders:({speed,strength,direction})=>{
    const a=direction*rad,shove={front:strength*Math.cos(a),side:strength*Math.sin(a)};
    return speed<.3?[pace(speed),{shove,stand:.6}]:[{...pace(speed),steps:2},{shove,steps:6}]
   }}
 };
 const SEED='The seed is a whole number from 0',whole=v=>Number.isInteger(v)&&v>=0,lively=(made,seed)=>({...made,...(seed===undefined?{}:{seed}),habits:seed===undefined?null:Recipes.habits(seed)});
 function recipe(skill,settings={}){
  const own=skills[skill];if(!own)throw Error('Unknown skill '+skill+'. Choose '+Object.keys(skills).join(', '));
  const ranges=own.settings,s={};
  for(const k in settings)if(!(k in ranges)&&k!=='seed')throw Error(skill+' has no setting '+k+'. Choose '+Object.keys(ranges).join(', '));
  for(const k in ranges){
   const v=s[k]=settings[k]??ranges[k][2],[least,most,,grain]=ranges[k];
   if(!(Number.isFinite(v)&&v>=least&&v<=most))throw Error(k+' of '+skill+' goes from '+least+' to '+most);
   if(grain===1&&!Number.isInteger(v))throw Error(k+' of '+skill+' is a whole number')
  }
  if(settings.seed!==undefined&&!whole(settings.seed))throw Error(SEED);
  return lively({skill,settings:s,orders:own.orders(s)},settings.seed)
 }
 // Checks orders written by hand or by an agent, so that a slip is named before anything is solved.
 const PACE={stand:[0,10],walk:skills.walk.settings.speed,run:skills.run.settings.speed},WORDS=['stand','walk','run','turn','shove','steps','seconds'];
 function written(given){
  const need=(ok,text)=>{if(!ok)throw Error(text)},number=(v,a,b)=>Number.isFinite(v)&&v>=a&&v<=b,plain=v=>v&&typeof v==='object'&&!Array.isArray(v);
  need(plain(given)&&Array.isArray(given.orders),'A journey needs a list of orders');
  const {label='Journey',orders,seed,...other}=given;
  need(!Object.keys(other).length,'Unknown entry '+Object.keys(other)[0]+'. Use label, seed and orders');
  need(typeof label==='string'&&label.length<80,'The label is a short text');need(seed===undefined||whole(seed),SEED);
  need(orders.length>=1&&orders.length<=40,'Give between 1 and 40 orders');
  let going=null;
  orders.forEach((o,i)=>{
   const at='Order '+(i+1);need(plain(o),at+' is written in braces, like {"walk": 1.3, "steps": 4}');
   for(const k in o)need(WORDS.includes(k),at+': unknown word '+k+'. Use '+WORDS.join(', '));
   const kinds=Object.keys(PACE).filter(k=>k in o);need(kinds.length<2,at+': choose one of stand, walk and run');
   for(const k of kinds)need(number(o[k],PACE[k][0],PACE[k][1]),at+': '+k+(k==='stand'?' is a time in seconds, up to 10':' is a speed from '+PACE[k][0]+' to '+PACE[k][1]+' metres a second'));
   if(!i)need(kinds.length&&!o.turn&&!o.shove,'The first order says how the movement begins: stand, walk or run');
   need(kinds.length||'turn' in o||'shove' in o||'steps' in o||'seconds' in o,at+' says nothing');going=kinds[0]||going;
   if('steps' in o)need(going!=='stand'&&number(o.steps,.5,60),at+(going==='stand'?': a standing body takes no steps. Give stand a time instead':': steps goes from 0.5 to 60'));
   if('seconds' in o)need(!('steps' in o)&&number(o.seconds,.1,60),at+('steps' in o?': choose one of steps and seconds':': seconds goes from 0.1 to 60'));
   if('turn' in o)need(number(o.turn,-180,180),at+': turn is an angle in degrees, up to 180 either way');
   if('shove' in o)need(plain(o.shove)&&Object.keys(o.shove).length&&Object.keys(o.shove).every(k=>['front','side','up'].includes(k)&&number(o.shove[k],-2,2)),at+': shove is front, side and up, in metres a second for the whole body, up to 2')
  });
  return lively({label,orders},seed)
 }
 // The orders of a clip up to a moment, and then a shove.
 function shoved(orders,{move},time,shove){
  const last=move.chose.findLast(c=>c.at<=time),i=last?last.order-1:0,{steps,seconds,...order}=orders[i];
  const rests='stand' in orders.slice(0,i+1).findLast(o=>Object.keys(PACE).some(k=>k in o));
  return [...orders.slice(0,i),{...order,seconds:Math.max(.1,Math.round(1e3*(time-(last?last.at:0)))/1e3)},rests?{shove,stand:.8}:{shove,steps:6}]
 }
 // The table of gaits solved before: whole numbers and one scale. Between two speeds lies something between two gaits.
 function gaits(file){
  const raw=typeof atob==='function'?Uint8Array.from(atob(file.weights),c=>c.charCodeAt(0)):Buffer.from(file.weights,'base64');
  if(raw.length!==2*file.count)throw Error('Incomplete table of gaits');
  const all=new Int16Array(raw.buffer.slice(raw.byteOffset,raw.byteOffset+raw.length)),size=file.count/file.gaits.length;
  const table=file.gaits.map((g,i)=>({...g,control:Float64Array.from(all.subarray(i*size,(i+1)*size),v=>v*file.scale)}));
  return (kind,speed)=>{
   const own=table.filter(g=>g.kind===kind);let i=0;while(i<own.length-2&&own[i+1].speed<speed)i++;
   return between(own[i],own[i+1]||own[i],speed)
  }
 }
 // What a gait between two others begins with
 function between(a,b,speed){
  const u=b===a?0:clamp((speed-a.speed)/(b.speed-a.speed),0,1),mix=(x,y)=>x+(y-x)*u;
  return {step:mix(a.step,b.step),worth:mix(a.worth,b.worth),roll:u<.5?a.roll:b.roll,control:a.control.map((v,k)=>mix(v,b.control[k]))}
 }
 // What was solved before, by the orders that led there. The oldest answers go first. And one piece of unfinished work.
 function memory(most=120){
  const all=new Map();let half=null;
  return {
   heard:k=>all.get(k),
   tell(k,answer){all.set(k,answer);if(all.size>most)all.delete(all.keys().next().value);if(half?.k===k)half=null},
   keep(k,begin){if(half?.k!==k)half={k,work:begin()};return half.work}
  }
 }
 /* One of a team, in a thread of its own. What comes in: a recipe to begin with, null to stop, or what another one found.
    What goes out: what this one found. post sends it, later calls back soon, so that news can come in between. */
 function member(kit,table,post,later){
  const known=memory();let run=null,waiting=false;
  function work(){
   waiting=false;const end=performance.now()+30;
   while(run&&performance.now()<end){const s=run.next();if(s.done)run=null;else if(s.value==='wait')return}
   if(run){waiting=true;later(work)}
  }
  return ({recipe,number,of,key,answer})=>{
   if(key)known.tell(key,answer);
   else run=recipe&&kit.perform(recipe,{gaits:table,team:{...known,mine:i=>i%of===number,tell(key,answer){known.tell(key,answer);post({key,answer})}}});
   if(!waiting)work()
  }
 }
 return {create,recipe,written,shoved,skills,gaits,between,memory,member,N,BLOCKS}
})();
if(typeof module!=='undefined'&&module.exports)module.exports=Steps;
