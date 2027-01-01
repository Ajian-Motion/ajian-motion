/* Turns a readable recipe into a plan for the physics solver, and the solved movement into portable poses.
   Pure functions. No file, clock or network access.

   A recipe names a few key poses and the moments when the feet leave and meet the floor. Angles are degrees
   away from the relaxed stance and positive in the natural direction of each joint. */
'use strict';
const Moves=(()=>{
 const Engine=typeof Physics==='undefined'?require('./physics.js'):Physics,Native=typeof Kernel==='undefined'?require('./kernel.js'):Kernel;
 const F64=n=>new Float64Array(n),rad=Math.PI/180;
 const LIMB={hip:0,knee:0,point:0,toes:0,splay:0,arm:0,spread:0,elbow:0,roll:0,wrist:0,shrug:0,grip:0};
 const TRUNK={spine:0,twist:0,side:0,nod:0,look:0};
 const FACING=['lean','turn','tilt','spin'];

 const mul=(A,B)=>{const C=F64(9);for(let i=0;i<3;i++)for(let j=0;j<3;j++)C[3*i+j]=A[3*i]*B[j]+A[3*i+1]*B[3+j]+A[3*i+2]*B[6+j];return C};
 const flip=A=>Float64Array.of(A[0],A[3],A[6],A[1],A[4],A[7],A[2],A[5],A[8]);
 const spare=F64(9);
 const about=(x,y,z)=>{const R=F64(9);Engine.turn(x,y,z,R,spare);return R};
 function quaternion(R){
  const t=R[0]+R[4]+R[8],q=t>0?[R[7]-R[5],R[2]-R[6],R[3]-R[1],1+t]
   :R[0]>R[4]&&R[0]>R[8]?[1+R[0]-R[4]-R[8],R[1]+R[3],R[2]+R[6],R[7]-R[5]]
   :R[4]>R[8]?[R[1]+R[3],1+R[4]-R[0]-R[8],R[5]+R[7],R[2]-R[6]]:[R[2]+R[6],R[5]+R[7],1+R[8]-R[0]-R[4],R[3]-R[1]];
  const n=Math.hypot(...q);return q.map(v=>v/n)
 }
 function vector(R){
  let [x,y,z,w]=quaternion(R);if(w<0){x=-x;y=-y;z=-z;w=-w}
  const s=Math.hypot(x,y,z),k=s<1e-9?2:2*Math.atan2(s,w)/s;
  return [k*x,k*y,k*z]
 }
 // Values through the keys without overshoot.
 function through(times,values){
  const n=times.length,d=[],m=new Array(n).fill(0);
  for(let i=0;i+1<n;i++)d.push((values[i+1]-values[i])/(times[i+1]-times[i]));
  for(let i=1;i+1<n;i++)if(d[i-1]*d[i]>0){
   const h=times[i]-times[i-1],k=times[i+1]-times[i],a=2*k+h,b=k+2*h;m[i]=(a+b)/(a/d[i-1]+b/d[i])
  }
  return t=>{
   if(t<=times[0])return values[0];if(t>=times[n-1])return values[n-1];
   let i=0;while(t>times[i+1])i++;
   const h=times[i+1]-times[i],u=(t-times[i])/h,v=u*u,w=v*u;
   return values[i]*(1-3*v+2*w)+values[i+1]*(3*v-2*w)+h*(m[i]*(u-2*v+w)+m[i+1]*(w-v))
  }
 }

 // module: the compiled solver, see kernel.js. With null it runs as it is written in physics.js, the same but slower.
 function create(body,module=Native.ready()){
  const engine=Engine.create(body);if(module)engine.solve=Native.create(engine,module).solve;
  const {nd,nj,nc,first}=engine,name=body.names,find=n=>name.indexOf(n);
  const S={};name.forEach((n,i)=>S[n]=first[i]);
  // Direction of each upper arm in the stance: the axis for rolling it.
  const long={};
  for(const side of ['left','right']){
   const R=body.stance[find(side+'UpperArm')],v=body.offset[find(side+'LowerArm')],n=Math.hypot(...v);
   long[side]=[0,1,2].map(i=>(R[3*i]*v[0]+R[3*i+1]*v[1]+R[3*i+2]*v[2])/n)
  }

  // Joint angles of one key pose. Words for a limb count for both sides unless left or right says otherwise.
  function pose(key){
   const q=F64(nd),put=(joint,values)=>values.forEach((v,i)=>q[S[joint]+i]=v*rad);
   const trunk={...TRUNK,...key};
   put('spine',[.55*trunk.spine,.5*trunk.twist,-.5*trunk.side]);put('chest',[.45*trunk.spine,.5*trunk.twist,-.5*trunk.side]);
   put('neck',[.45*trunk.nod,.45*trunk.look,0]);put('head',[.55*trunk.nod,.55*trunk.look,0]);
   for(const side of ['left','right']){
    const s=side==='left'?-1:1,a={...LIMB};
    for(const from of [key,key[side]||{}])for(const word in LIMB)if(from[word]!==undefined)a[word]=from[word];
    put(side+'UpperLeg',vector(mul(about(-a.hip*rad,0,0),about(0,0,s*a.splay*rad))).map(v=>v/rad));
    put(side+'LowerLeg',[a.knee]);put(side+'Foot',[a.point,0,0]);put(side+'Toes',[-a.toes]);
    const [x,y,z]=long[side],r=-s*a.roll*rad;
    const arm=mul(mul(about(-a.arm*rad,0,0),about(0,0,s*a.spread*rad)),about(r*x,r*y,r*z));
    put(side+'Shoulder',[0,0,s*a.shrug]);
    put(side+'UpperArm',vector(arm).map(v=>v/rad));put(side+'LowerArm',[-a.elbow]);put(side+'Hand',[0,0,-s*a.wrist])
   }
   return q
  }
  const facing=(lean,turn,tilt,spin)=>mul(mul(mul(about(0,turn*rad,0),about(lean*rad,0,0)),about(0,0,-tilt*rad)),about(0,spin*rad,0));

  function plan(recipe,{fps=60,mirror=recipe.mirror??false}={}){
   const seconds=recipe.seconds,n=Math.round(seconds*fps)+1,dt=seconds/(n-1),gravity=recipe.gravity??9.81;
   const frame=t=>Math.max(0,Math.min(n-1,Math.round(t/dt))),keys=recipe.poses.map(k=>({...k,frame:frame(k.at)}));
   const at=keys.map(k=>k.at),angles=keys.map(pose);

   // Which part of which sole touches the floor. Heels leave early, toes arrive first.
   const on=new Uint8Array(n*nc).fill(1),floor=F64(n*nc);
   for(const f of recipe.flights||[])body.contacts.forEach((c,i)=>{
    const side=name[c.joint].startsWith('left')?'left':'right',own={...f,...f[side]};
    const early={heel:.1,ball:.03,toe:0}[c.part],late={heel:.05,ball:0,toe:0}[c.part];
    const from=frame(own.leave-early)+1,to=frame(own.land+late);
    // A free foot keeps clear of the floor, more so the further it is from touching it. That stops it from skimming.
    for(let t=from;t<to;t++){on[t*nc+i]=0;floor[t*nc+i]=Math.min(.03,.3*dt*Math.min(t-from+1,to-t))}
   });

   // Facing through the keys. The solver measures the hips from this path, so any number of turns is fine.
   const ref=F64(9*n),hips=FACING.map(word=>{
    // A held pose stands upright again, after however many whole turns.
    const known=keys.filter(k=>k[word]!==undefined||k.hold);let last=0;
    return through(known.map(k=>k.at),known.map(k=>last=k[word]??360*Math.round(last/360)))
   });
   for(let t=0;t<n;t++)ref.set(facing(...hips.map(f=>f(t*dt))),9*t);

   const guess=F64(n*nd),lines=Array.from({length:nd},(_,k)=>through(at,angles.map(q=>q[k])));
   for(let t=0;t<n;t++)for(let k=6;k<nd;k++)guess[t*nd+k]=lines[k](t*dt);
   const travel=[recipe.travel?.side||0,recipe.travel?.front||0];
   const home=root(guess,ref,on,n,dt,gravity,travel);

   const key=F64(n*nd),keyW=F64(n*nd),still=F64(n),rest=F64(nd),restW=F64(nd).fill(.03),clear=F64(nj).fill(.07);
   for(let k=0;k<6;k++)restW[k]=0;
   for(const part of ['neck','head','leftShoulder','rightShoulder','leftHand','rightHand'])for(let k=0;k<3;k++)restW[S[part]+k]=.2;
   for(const side of ['left','right'])for(const part of ['Foot','Toes'])clear[find(side+part)]=-1;
   keys.forEach((k,i)=>{
    const w=k.weight??(k.hold?300:1.2);
    for(let t=k.frame;t<=(k.hold?k.frame+1:k.frame);t++){
     const f=Math.min(n-2,Math.max(1,t));
     for(let a=6;a<nd;a++){key[f*nd+a]=angles[i][a];keyW[f*nd+a]=w}
     if(k.lean!==undefined||k.hold)for(let a=3;a<6;a++)keyW[f*nd+a]=3*w
    }
   });
   // Quiet at both ends. Once the last landing is caught, the body stands up calmly instead of bouncing back.
   const landed=Math.max(0,...(recipe.flights||[]).map(f=>f.land)),grows=(v,from,to)=>landed?Math.max(0,Math.min(1,(v-from)/Math.max(.1,to-from))):0;
   for(let t=0;t<n;t++){
    const caught=grows(t*dt,landed+.1,landed+.2),done=grows(t*dt,landed+.3,seconds-.24);
    still[t]=t<4||t>=n-14?1.4:.03+.25*caught+.5*done*done
   }
   // Where the move begins, passes and ends. Only a standing body tells how far the feet have gone, so the end counts most.
   for(const [t,w] of [[1,400],...(recipe.flights||[]).slice(0,-1).map(f=>[frame(f.land+.2),20]),[n-2,400]])
    for(const a of [0,2]){key[t*nd+a]=guess[t*nd+a];keyW[t*nd+a]=w}
   // Hands on the shins, or both legs side by side, for as long as the recipe asks.
   const holds=(recipe.holds||[]).flatMap(h=>{
    const w=F64(n),legs=h.what==='legs';
    for(let t=0;t<n;t++){const u=Math.min((t*dt-h.from)/.06,(h.to-t*dt)/.06);w[t]=u<=0?0:(h.weight??(legs?150:40))*Math.min(1,u)}
    if(legs)return [-.04,-.32].map(y=>({a:find('leftLowerLeg'),ao:[.05,y,0],b:find('rightLowerLeg'),bo:[-.05,y,0],w}));
    return ['left','right'].map((side,i)=>({a:find(side+'Hand'),ao:[0,-.03,0],b:find(side+'LowerLeg'),bo:[i?.055:-.055,-.13,.075],w}))
   });
   const made={n,dt,gravity,mirror,ref,on,floor,home,travel,rest,restW,key,keyW,still,clear,holds,recipe,at,grip:['left','right'].map(side=>keys.map(k=>k[side]?.grip??k.grip??0))};
   if(mirror)even(made,guess);
   return {plan:made,guess}
  }

  // Exactly the same on both sides, and nothing to the side.
  function even(p,guess){
   const {into,sign}=engine.reduction(true);
   for(const row of [guess,p.key])for(let t=0;t<p.n;t++){
    const sum=new Map();
    for(let k=0;k<nd;k++){const z=into[k];if(z<0){row[t*nd+k]=0;continue}(sum.get(z)||sum.set(z,[]).get(z)).push(sign[k]*row[t*nd+k])}
    for(let k=0;k<nd;k++)if(into[k]>=0){const v=sum.get(into[k]);row[t*nd+k]=sign[k]*v.reduce((a,b)=>a+b)/v.length}
   }
  }

  // Where the hips go: soles on the floor while they touch, and the arc of a thrown body in between.
  function root(q,ref,on,n,dt,gravity,travel){
   const s=limp(q,ref,n),c=F64(3*n),spans=airborne(on,n);let home=null;
   for(let t=0;t<n;t++){
    let x=0,y=0,z=0,k=0;
    for(let i=0;i<nc;i++)if(on[t*nc+i]){x+=s.C[3*(t*nc+i)];y+=s.C[3*(t*nc+i)+1];z+=s.C[3*(t*nc+i)+2];k++}
    if(!k)continue;
    const done=spans.filter(v=>v[1]<=t).length/Math.max(1,spans.length);
    if(!home)home=[x/k,z/k];
    [home[0]-x/k+done*travel[0],-y/k,home[1]-z/k+done*travel[1]].forEach((v,i)=>c[3*t+i]=v+s.MC[3*t*nj+i])
   }
   hang(q,s,c,spans,dt,gravity);
   return home
  }
  // The body with its hips at zero.
  function limp(q,ref,n){
   for(let t=0;t<n;t++)for(let k=0;k<3;k++)q[t*nd+k]=0;
   const s=engine.state(n);engine.place(s,q,ref);return s
  }
  // From the last frame on the floor to the first one back on it.
  function airborne(on,n){
   const spans=[],down=t=>{for(let i=0;i<nc;i++)if(on[t*nc+i])return true;return false};
   for(let t=0,from=-1;t<n;t++){if(!down(t)){if(from<0)from=t-1}else if(from>=0){spans.push([from,t]);from=-1}}
   return spans
  }
  // Hangs the body on the path c of its mass centre. In the air that path is the arc of a thrown body, whatever c says.
  function hang(q,s,c,spans,dt,gravity){
   for(const [a,b] of spans)for(let t=a+1,T=(b-a)*dt;t<b;t++){
    const u=(t-a)/(b-a);
    for(let i=0;i<3;i++)c[3*t+i]=c[3*a+i]*(1-u)+c[3*b+i]*u+(i===1?.5*gravity*T*T*u*(1-u):0)
   }
   for(let t=0;3*t<c.length;t++)for(let i=0;i<3;i++)q[t*nd+i]=c[3*t+i]-s.MC[3*t*nj+i]
  }

  // The 207 numbers of every frame: hips in metres, then 51 local quaternions.
  // One frame of a placed body as the 207 numbers of a clip. grips: how far each hand is closed.
  const slot=new Map(body.joints.map((j,i)=>[j,i])),digit=new Map(body.digits.map(d=>[d.joint,d])),thumb=body.joints[find('leftHand')]+15;     // the last digit of the left hand
  function row(s,t,grips,out,o=0){
   for(let i=0;i<3;i++)out[o+i]=s.P[3*t*nj+i];
   body.order.forEach((id,k)=>{
    let R;
    if(slot.has(id)){
     const j=slot.get(id),own=s.R.subarray(9*(t*nj+j),9*(t*nj+j)+9);
     R=j?mul(flip(s.R.subarray(9*(t*nj+body.parent[j]),9*(t*nj+body.parent[j])+9)),own):own
    }else{const d=digit.get(id),g=grips[id>thumb?1:0];R=about(...d.rest.map((v,i)=>v+g*d.fold[i]))}
    out.set(quaternion(R),o+3+4*k)
   });
   return out
  }
  function bake(plan,q){
   const {n,dt}=plan,s=engine.state(n),out=F64(207*n),grips=plan.grip.map(v=>through(plan.at,v));
   engine.place(s,q,plan.ref);
   for(let t=0;t<n;t++){
    row(s,t,grips.map(g=>g(t*dt)),out,207*t);
    if(t)for(let o=207*t+3;o<207*t+207;o+=4){let e=0;for(let i=0;i<4;i++)e+=out[o+i]*out[o-207+i];if(e<0)for(let i=0;i<4;i++)out[o+i]=-out[o+i]}
   }
   return out
  }
  // The same rows as seen in a mirror.
  function mirrored(rows){
   const {twin}=engine.reduction(true),out=F64(rows.length);
   for(let t=0;t<rows.length;t+=nd)for(let j=0;j<nj;j++){
    const from=first[j],to=first[twin(j)];
    for(let k=0;k<engine.count[j];k++){
     const turn=j?k:k-3;                                   // the hips begin with their place: only x changes sign
     out[t+to+k]=(turn<0?(k?1:-1):turn?-1:1)*rows[t+from+k]
    }
   }
   return out
  }
  const clock=plan=>Array.from({length:plan.n},(_,t)=>t*plan.dt);
  // An expert speaks of the mass centre and of the pose around it, never of the hips. Hips race around the mass centre in a
  // flip, where a small slip in the pose would look like a great force. So even a rough answer flies on a true arc.
  const recall=(experts,plan)=>unfold(plan,experts.answer(plan.recipe.skill,question(plan.recipe).x));
  function unfold(plan,rows){
   const {n,dt,ref,on,gravity,recipe,home,travel}=plan,q=between(question(recipe).left?mirrored(rows):rows,nd,moments(recipe),clock(plan)),c=F64(3*n);
   for(let t=0;t<n;t++)for(let i=0;i<3;i++)c[3*t+i]=q[t*nd+i];
   const s=limp(q,ref,n),spans=airborne(on,n),[up,down]=spans[0],last=n-1;
   // The feet stand exactly where they should before and after the flight. The flight takes up the difference.
   for(const [i,k] of [[0,0],[1,2]]){
    const off=t=>{let v=0;for(let j=0;j<nc;j++)v+=s.C[3*(t*nc+j)+k];return v/nc+c[3*t+k]-s.MC[3*t*nj+k]-home[i]},from=off(0),to=off(last)-travel[i];
    for(let t=0;t<n;t++)c[3*t+k]-=from+(to-from)*Math.max(0,Math.min(1,(t-up)/(down-up)))
   }
   hang(q,s,c,spans,dt,gravity);
   return q
  }
  // What the expert should have said for a solved movement.
  function lesson(plan,q){
   const {n,ref,recipe}=plan,s=engine.state(n),rows=q.slice();engine.place(s,q,ref);
   for(let t=0;t<n;t++)for(let i=0;i<3;i++)rows[t*nd+i]=s.MC[3*t*nj+i];
   const y=between(rows,nd,clock(plan),moments(recipe));
   return question(recipe).left?mirrored(y):y
  }
  // How much force and twist a movement needs from nowhere, once the floor has done all it can.
  function nowhere(plan,q){
   const run=engine.solve(plan,q,{stages:[[30000,0]]});let step;
   while(!(step=run.next()).done);
   return step.value
  }
  // From a recipe to a finished clip. Stops for breath every few milliseconds, so a page stays awake.
  function* perform(recipe,{fps=60,experts=null,watch=null,enough=1e-3}={}){
   const {plan:made,guess}=plan(recipe,{fps}),known=!!experts&&!!recipe.skill&&experts.knows(recipe.skill)&&familiar(recipe);
   const start=known?recall(experts,made):guess,r=yield* settle(made,guess,known?start:null,{enough,watch});
   return {...r,plan:made,start,rough:guess,known,clip:clip(made,r)}
  }
  // From an expert's answer the laws can be firm at once. Now and then such an answer leads nowhere, and then the written
  // poses get their turn.
  function* settle(plan,guess,answer,options){
   if(!answer)return yield* engine.solve(plan,guess,options);
   const r=yield* engine.solve(plan,answer,{...options,stages:POLISH});
   if(r.force<=TRUE)return r;
   const s=yield* engine.solve(plan,guess,options);
   return s.force<r.force?s:r
  }
  // The portable file: poses, what was asked for, and how the floor pushed on each foot.
  function clip(made,r){
   const {recipe,n,dt}=made,rows=bake(made,r.q),tidy=v=>v===null?v:Math.round(v*1e6)/1e6;
   const move={version:1,...(recipe.skill?{skill:recipe.skill,settings:recipe.settings}:{label:recipe.label}),...(recipe.seed===undefined?{}:{seed:recipe.seed}),gravity:recipe.gravity??GRAVITY[2]};
   return {
    duration:tidy(dt*(n-1)),controller:'physics',poses:Array.from({length:n},(_,t)=>Array.from(rows.subarray(207*t,207*t+207),tidy)),
    move:{...move,nowhere:{force:tidy(r.force),twist:tidy(r.twist)}},...(r.forces?{floor:push(made,r)}:{})
   }
  }
  // For every frame, left foot then right: the force in body weights and the point where it presses.
  function push(made,{q,forces}){
   const {n,ref}=made,s=engine.state(n),out=[];engine.place(s,q,ref);
   for(let t=0;t<n;t++){
    const row=[];
    for(const side of ['left','right']){
     const f=[0,0,0],p=[0,0,0];let load=0;
     body.contacts.forEach((c,i)=>{
      if(!name[c.joint].startsWith(side))return;
      const o=3*(t*nc+i),v=Math.max(0,forces[o+1]);
      for(let k=0;k<3;k++){f[k]+=forces[o+k];p[k]+=v*s.C[o+k]}load+=v
     });
     row.push(...f,...p.map(v=>load>1e-6?v/load:0))
    }
    out.push(row.map(v=>Math.round(v*1e4)/1e4))
   }
   return out
  }
  return {engine,pose,plan,row,bake,clip,facing,mirrored,recall,unfold,lesson,nowhere,settle,perform}
 }

 // Small habits that differ from take to take: which arm leads, how the feet stand, where the weight falls.
 // The same seed always gives the same six numbers between -1 and 1.
 function habits(seed){
  let v=(Math.imul(seed^0x5bd1e995,0x9e3779b1)>>>0)||1;
  return Array.from({length:6},()=>{v^=v<<13;v^=v>>>17;v^=v<<5;return ((v>>>0)/4294967295*2-1)*.9})
 }
 function habit(key,h,i){
  const free=!key.hold,side=(s,base)=>{
   const own={...key,...base},add={};
   const of=(word,v)=>{add[word]=(own[word]??0)+v};
   of('hip',s*(1.7*h[1]+(free?3*h[3]:0)));of('knee',s*(free?4*h[3]:0)+1.2*h[1]*s);
   if(free){of('arm',s*(6*h[0]+2*h[4]*(i%2?1:-1)));of('elbow',7*s*h[5]);of('spread',3*s*h[2]);of('wrist',5*s*h[0])}
   return {...base,...add}
  };
  const out={...key,left:side(-1,key.left),right:side(1,key.right)};
  if(free){
   out.look=(key.look||0)+3*h[2];out.side=(key.side||0)+1.6*h[4];
   if(key.lean!==undefined){out.turn=(key.turn||0)+1.2*h[2];out.tilt=(key.tilt||0)+.5*h[4]}
  }
  return out
 }

 // Without a seed both sides do the same. With one, the small habits of a person come in. The feet, too, land one
 // shortly after the other.
 function lively(made,seed,own){
  const h=own??(seed===undefined?[0,0,0,0,0,0]:habits(seed)),late=h[3]<0?'left':'right';
  if(!h.some(v=>v))return {...made,habits:h};
  const flights=made.flights.map(f=>f.left||f.right?f:{...f,[late]:{land:f.land+.04*Math.abs(h[3])}});
  return {...made,...(seed===undefined?{}:{seed}),habits:h,flights,poses:made.poses.map((k,i)=>habit(k,h,i))}
 }

 // Skills. A few plain settings in, key poses and floor times out. Settings are [least, most, usual].
 const REST={at:0,hold:true},frames=t=>Math.round(t*60)/60;
 // Time in the air for a rise in metres, in whole frames so that the feet meet the floor exactly on one.
 const flight=(height,gravity)=>frames(Math.sqrt(8*height/gravity));
 // To stop a fall from height h within a crouch of depth d takes 1 + h/d body weights. A higher fall bends deeper.
 const land=(down,facing,height)=>{
  const {lean=0,turn=0,tilt=0,spin=0}=facing,f=v=>({lean:lean+v,turn,tilt,spin}),soft=.75+1.1*height;
  return [
   {at:down+.18+.1*height,...f(25),spine:11,nod:-12,hip:60*soft,knee:66*soft,point:-20,arm:42,elbow:24,spread:12,grip:.1,weight:1.6},
   {at:down+.9,...f(5),spine:3,nod:-2,hip:15,knee:18,point:-5,arm:13,elbow:14,spread:3,weight:.7},
   {at:down+1.35,...f(0),hold:true}]
 };
 const skills={
  jump:{
   settings:{height:[.15,.6,.38],travel:[-.4,1.2,0],arms:[.4,1,.9]},
   recipe({height,travel,arms,gravity}){
    const up=.95,T=flight(height,gravity),down=up+T,go=travel*14;
    return {label:'Jump',seconds:frames(down+1.6),flights:[{leave:up,land:down}],travel:{front:travel},poses:[
     REST,
     {at:.3,lean:2,spine:-2,hip:4,knee:8,arm:55*arms,elbow:16,spread:-4},
     {at:.62,lean:32,spine:16,nod:-20,hip:78,knee:84,point:-24,arm:-48*arms,elbow:10,spread:-2,grip:.2},
     {at:up,lean:Math.max(-6,Math.min(16,2+go)),spine:-5,nod:-4,hip:-6,knee:3,point:40,toes:24,arm:154*arms,elbow:14,spread:2,grip:-.2},
     {at:up+.5*T,spine:4,hip:16+34*height,knee:24+60*height,point:26,arm:112*arms,elbow:20,spread:8,grip:-.1},
     {at:down,lean:9-go*.4,spine:6,nod:-4,hip:32+go*1.4,knee:32,point:14,arm:62,elbow:18,spread:10,grip:-.15},
     ...land(down,{},height)
    ]}
   }
  },
  backflip:{
   side:'twist',settings:{height:[.38,.75,.52],travel:[-.7,.1,-.25],tuck:[.75,1.1,1],twist:[-360,360,0]},
   recipe({height,travel,tuck,twist,gravity}){
    const up=1,T=flight(height,gravity),down=up+T,w=Math.min(1,Math.abs(twist)/360),s=Math.sign(twist)||1,close=tuck*(1-.55*w);
    return {label:'Backflip',seconds:frames(down+1.6),flights:[{leave:up,land:down}],travel:{front:travel},
     holds:w<.2?[{from:up+.36*T,to:up+.62*T,weight:40*(1-5*w)}]:[{what:'legs',from:up+.06*T,to:down-.04*T,weight:150*Math.min(1,1.5*w)}],poses:[
     REST,
     {at:.32,lean:0,spine:-3,hip:2,knee:6,arm:95,elbow:10,spread:-4,nod:-2,grip:-.1},
     {at:.66,lean:36,spine:14,nod:-20,hip:82,knee:86,point:-26,arm:-46,elbow:8,spread:-4,grip:.2},
     {at:up,lean:-13,spin:s*10*w,spine:-9,nod:-6,hip:-8,knee:5,point:40,toes:26,arm:154,elbow:14,spread:-2,grip:-.25},
     {at:up+.48*T,spine:42*close,nod:16*(1-w),hip:116*close,knee:122*close,point:18,arm:62,elbow:52+34*w,spread:2-14*w,grip:.45,weight:1.2-.6*w},
     {at:up+.76*T,spine:8,nod:-26,hip:74-34*w,knee:66-34*w,point:22,arm:70,elbow:22+30*w,spread:8,grip:-.1,weight:.6},
     {at:down,lean:-360+12,spin:twist,spine:12,nod:-4,hip:50,knee:40,point:8,arm:70,elbow:14,spread:8,grip:-.2,weight:6},
     ...land(down,{lean:-360,spin:twist},height)
    ]}
   }
  },
  frontflip:{
   settings:{height:[.38,.75,.52],travel:[0,1,.45],tuck:[.75,1.1,1]},
   recipe({height,travel,tuck,gravity}){
    const up=1,T=flight(height,gravity),down=up+T;
    return {label:'Front flip',seconds:frames(down+1.6),flights:[{leave:up,land:down}],travel:{front:travel},
     holds:[{from:up+.36*T,to:up+.62*T}],poses:[
     REST,
     {at:.32,lean:0,spine:-3,hip:2,knee:6,arm:110,elbow:16,spread:0,nod:-2,grip:-.1},
     {at:.66,lean:30,spine:12,nod:-18,hip:74,knee:82,point:-24,arm:-20,elbow:14,spread:4,grip:.2},
     {at:.86,lean:20,spine:5,nod:-8,hip:48,knee:62,point:-8,arm:92,elbow:24,spread:2,weight:.5},
     {at:up,lean:15,spine:4,nod:2,hip:6,knee:6,point:40,toes:26,arm:146,elbow:18,spread:0,grip:-.2},
     {at:up+.48*T,spine:42*tuck,nod:24,hip:116*tuck,knee:122*tuck,point:18,arm:62,elbow:52,spread:2,grip:.45},
     {at:down,lean:360-2,spine:10,nod:-4,hip:36,knee:32,point:10,arm:56,elbow:14,spread:14,grip:-.2,weight:2.4},
     ...land(down,{lean:360},height)
    ]}
   }
  },
  sideflip:{
   side:'travel',settings:{height:[.4,.75,.55],travel:[-.9,.9,.45],tuck:[.75,1.1,1]},
   recipe({height,travel,tuck,gravity}){
    const up=1,T=flight(height,gravity),down=up+T,s=travel<0?-1:1,lead=s>0?'right':'left',other=s>0?'left':'right';
    return {label:'Side flip',seconds:frames(down+1.6),flights:[{leave:up,land:down-.04,[other]:{land:down}}],travel:{side:travel},poses:[
     REST,
     {at:.32,lean:0,spine:-3,hip:2,knee:6,arm:84,elbow:14,spread:4,nod:-2,grip:-.1},
     {at:.67,lean:30,tilt:-s*4,side:-s*6,spine:12,nod:-16,hip:74,knee:80,point:-24,arm:-32,elbow:14,spread:6,grip:.2},
     {at:up,lean:2,tilt:s*13,side:s*10,spine:0,nod:0,hip:0,knee:5,point:40,toes:26,arm:150,elbow:16,spread:4,grip:-.2,[lead]:{hip:8,knee:14}},
     {at:up+.48*T,spine:34*tuck,nod:10,hip:110*tuck,knee:120*tuck,splay:4,point:18,arm:64,elbow:50,spread:4,grip:.4},
     {at:down,lean:8,tilt:s*(360-10),spine:10,nod:-4,hip:40,knee:36,splay:6,point:10,arm:50,elbow:20,spread:22,grip:-.2,weight:4},
     ...land(down,{tilt:s*360},height)
    ]}
   }
  },
  spin:{
   side:'turn',settings:{height:[.2,.6,.42],turn:[-540,540,360],arms:[.4,1,.9]},
   recipe({height,turn,arms,gravity}){
    const up=.95,T=flight(height,gravity),down=up+T,s=(turn<0?-1:1)*Math.min(1,Math.abs(turn)/240),lead=turn<0?'left':'right',other=turn<0?'right':'left',w=Math.abs(s);
    return {label:'Spin jump',seconds:frames(down+1.6),flights:[{leave:up,land:down}],poses:[
     REST,
     {at:.62,lean:26,turn:-s*16,twist:-s*24,look:s*20,spine:12,nod:-14,hip:68,knee:76,point:-22,[other]:{arm:50*arms,spread:-26*w,elbow:40},[lead]:{arm:-44*arms,spread:12*w,elbow:30},grip:.2},
     {at:up,lean:-2,turn:s*52,twist:s*18,look:s*24,spine:-4,hip:-5,knee:4,point:40,toes:24,arm:112*arms,elbow:52,spread:-8,grip:.1},
     {at:up+.5*T,spine:2,hip:4,knee:14,point:36,splay:-3,arm:58,elbow:96,spread:-26,look:s*26,grip:.3},
     {at:down,lean:8,turn:turn-s*14,twist:-s*8,look:s*10,spine:5,hip:34,knee:35,point:14,arm:46,elbow:34,spread:22,grip:-.2,weight:2},
     ...land(down,{turn},height)
    ]}
   }
  }
 };
 const GRAVITY=[1.6,15,9.81],SEED='The seed is a whole number from 0',whole=v=>Number.isInteger(v)&&v>=0;
 function recipe(skill,settings={}){
  const own=skills[skill];if(!own)throw Error('Unknown skill '+skill+'. Choose '+Object.keys(skills).join(', '));
  const ranges={gravity:GRAVITY,...own.settings},s={};
  for(const k in settings)if(!(k in ranges)&&k!=='seed'&&!(k==='habits'&&Array.isArray(settings[k])))throw Error(skill+' has no setting '+k+'. Choose '+Object.keys(ranges).join(', '));
  for(const k in ranges){
   const v=s[k]=settings[k]??ranges[k][2],[least,most]=ranges[k];
   if(!(Number.isFinite(v)&&v>=least&&v<=most))throw Error(k+' of '+skill+' goes from '+least+' to '+most)
  }
  if(settings.seed!==undefined&&!whole(settings.seed))throw Error(SEED);
  const made={...own.recipe(s),skill,settings:s,gravity:s.gravity};
  return lively(made,settings.seed,settings.habits)
 }
 // Checks a recipe written by hand or by an agent, so that a slip is named before anything is solved.
 const WORDS=[...FACING,...Object.keys(TRUNK),...Object.keys(LIMB)];
 function written(given){
  const need=(ok,text)=>{if(!ok)throw Error(text)},number=(v,a,b)=>Number.isFinite(v)&&v>=a&&v<=b;
  const plain=(v,at)=>need(v&&typeof v==='object'&&!Array.isArray(v),at+' is written in braces, like {"at": 0}');
  const only=(v,words,at)=>{plain(v,at);for(const k in v)need(words.includes(k),at+': unknown word '+k+'. Use '+words.join(', '))};
  plain(given,'A move');need(Array.isArray(given.poses),'A move needs a list of poses');
  const {label='Move',seconds,poses,flights=[],holds=[],travel={},gravity=GRAVITY[2],seed,...other}=given;
  need(!Object.keys(other).length,'Unknown entry '+Object.keys(other)[0]+'. Use label, seconds, gravity, seed, travel, flights, holds and poses');
  need(typeof label==='string'&&label.length<80,'The label is a short text');need(seed===undefined||whole(seed),SEED);
  need(number(seconds,.6,8),'seconds goes from 0.6 to 8');need(number(gravity,GRAVITY[0],GRAVITY[1]),'gravity goes from '+GRAVITY[0]+' to '+GRAVITY[1]);
  need(travel&&typeof travel==='object'&&Object.keys(travel).every(k=>['front','side'].includes(k)&&number(travel[k],-3,3)),'travel is front and side in metres, up to 3');
  need(!Object.keys(travel).length||flights.length,'travel needs a flight. The feet stand still on the floor');
  need(Array.isArray(flights)&&Array.isArray(holds),'flights and holds are lists');
  need(poses.length>=2&&poses.length<=40,'Give between 2 and 40 poses');
  poses.forEach((k,i)=>{
   const at='Pose '+(i+1);plain(k,at);for(const side of ['left','right'])if(side in k)plain(k[side],at+' '+side);
   need(k.hold===undefined||k.hold===true,at+': hold is true or left out');need(number(k.at,0,seconds),at+' needs a time "at" within the move');need(!i||k.at>poses[i-1].at+.03,at+' comes too soon after the one before');
   for(const [side,part] of [['',k],['left ',k.left||{}],['right ',k.right||{}]])for(const word in part){
    if(['at','hold','weight','left','right'].includes(word)&&!side)continue;
    need((side?word in LIMB:WORDS.includes(word)),at+': unknown word '+side+word+'. Use '+(side?Object.keys(LIMB):WORDS).join(', '));
    if(word==='grip')need(number(part[word],-1,1),at+': '+side+'grip goes from -1 open to 1 closed');
    else need(number(part[word],-1800,1800),at+': '+side+word+' is an angle in degrees')
   }
   need(k.weight===undefined||number(k.weight,0,100),at+': weight goes from 0 to 100')
  });
  need(poses[0].at===0&&poses[0].hold===true&&poses.at(-1).hold===true,'Begin at 0 and end with a pose marked hold');
  flights.forEach((f,i)=>{
   const at='Flight '+(i+1);only(f,['leave','land','left','right'],at);for(const side of ['left','right'])if(side in f)only(f[side],['leave','land'],at+' '+side);
   need(number(f.leave,.2,seconds)&&number(f.land,f.leave+.08,seconds-.4),at+' needs leave and land, at least 0.08 s apart and 0.4 s before the end');
   need(!i||f.leave>flights[i-1].land+.1,at+' begins before the last one has landed');need(f.land-f.leave<=2.2,at+' is longer than 2.2 s');
   for(const side of ['left','right']){
    const own={...f,...f[side]};
    need(number(own.leave,.1,f.leave)&&number(own.land,f.land,seconds-.3),at+': the '+side+' foot leaves no later and lands no sooner than the whole body')
   }
  });
  holds.forEach((h,i)=>{
   const at='Hold '+(i+1);only(h,['from','to','what','weight'],at);need(number(h.from,0,seconds)&&number(h.to,h.from+.05,seconds),at+' needs from and to');
   need(['shins','legs'].includes(h.what??'shins'),at+' is shins, for hands on the shins, or legs, for legs side by side');need(number(h.weight??40,0,500),at+': weight goes from 0 to 500')
  });
  return lively({label,seconds,gravity,travel,flights,holds,poses},seed)
 }
 // One expert per skill. It hears the settings and the habits, and answers with the whole movement at sixty-one
 // moments: so many before, during and after the flight. A move to the left is a mirrored move to the right.
 // It practised on earth. Elsewhere the same moments lie further apart, which is a fair start for the solver.
 const PARTS=[20,13,27];
 function moments(recipe){
  const {leave,land}=recipe.flights[0],marks=[0,leave,land,recipe.seconds],out=[0];
  PARTS.forEach((k,p)=>{for(let i=1;i<=k;i++)out.push(marks[p]+(marks[p+1]-marks[p])*i/k)});
  return out
 }
 function question(recipe){
  const {settings,side}=skills[recipe.skill],left=side&&recipe.settings[side]<0,x=[];
  for(const k in settings){
   const [least,most]=settings[k];
   if(k==='height'){const [a,b,t]=[least,most,recipe.settings[k]].map(h=>flight(h,9.81));x.push(2*(t-a)/(b-a)-1)}  // as on earth
   else if(k===side)x.push(2*Math.abs(recipe.settings[k])/most-1);
   else x.push(2*(recipe.settings[k]-least)/(most-least)-1)
  }
  return {x:[...x,...recipe.habits.map(h=>left?-h:h)],left}
 }
 // An expert is asked only about settings like those it practised. Habits may stray a little.
 const familiar=recipe=>question(recipe).x.every((v,i,x)=>Math.abs(v)<=(i<x.length-6?1.02:1.1));
 // Its answer is nearly right, so the solver begins with firm laws.
 const POLISH=[[30000,40]];
 // Body weights. A movement that still needs more from nowhere is not possible as asked.
 const TRUE=.02;
 // Rows at one set of moments, read at another. Smooth through every row.
 function between(rows,width,from,to){
  const n=from.length,out=F64(to.length*width),slope=F64(n*width);
  for(let i=0;i<n;i++){
   const a=Math.max(0,i-1),b=Math.min(n-1,i+1),h=from[b]-from[a];
   for(let k=0;k<width;k++){
    if(a===i||b===i){slope[i*width+k]=(rows[b*width+k]-rows[a*width+k])/h;continue}
    const u=from[i]-from[a],v=from[b]-from[i];
    slope[i*width+k]=((rows[i*width+k]-rows[a*width+k])/u*v+(rows[b*width+k]-rows[i*width+k])/v*u)/h
   }
  }
  for(let j=0,i=0;j<to.length;j++){
   while(i<n-2&&to[j]>from[i+1])i++;
   const h=from[i+1]-from[i],u=Math.max(0,Math.min(1,(to[j]-from[i])/h)),v=u*u,w=v*u;
   for(let k=0;k<width;k++){
    const a=i*width+k,b=a+width;
    out[j*width+k]=rows[a]*(1-3*v+2*w)+rows[b]*(3*v-2*w)+h*(slope[a]*(u-2*v+w)+slope[b]*(w-v))
   }
  }
  return out
 }
 // Reads the weights once. The file holds whole numbers and one scale for each table.
 function experts(file){
  const raw=typeof atob==='function'?Uint8Array.from(atob(file.weights),c=>c.charCodeAt(0)):Buffer.from(file.weights,'base64');
  if(raw.length!==2*file.count)throw Error('Incomplete model');
  const all=new Int16Array(raw.buffer.slice(raw.byteOffset,raw.byteOffset+raw.length)),tables={};
  for(const [name,from,size,scale] of file.names)tables[name]=Float64Array.from(all.subarray(from,from+size),v=>v*scale);
  const layer=(name,x,out)=>{
   const W=tables[name+'.weight'],b=tables[name+'.bias'],n=b.length;
   for(let i=0;i<n;i++){let s=b[i];for(let k=0,o=i*x.length;k<x.length;k++)s+=W[o+k]*x[k];out[i]=s}
   return out
  };
  const soft=v=>{for(let i=0;i<v.length;i++)v[i]/=1+Math.exp(-v[i]);return v};
  return {
   knows:skill=>skill+'.last.bias' in tables,
   answer(skill,x){
    const size=n=>F64(tables[skill+n+'.bias'].length),a=soft(layer(skill+'.first',x,size('.first'))),b=soft(layer(skill+'.second',a,size('.second')));
    for(let i=0;i<b.length;i++)b[i]+=a[i];
    const z=layer(skill+'.third',b,size('.third')),plain=layer(skill+'.plain',x,size('.plain'));
    for(let i=0;i<z.length;i++)z[i]+=plain[i];
    const mean=tables[skill+'.last.bias'],W=tables[skill+'.last.weight'],out=Float64Array.from(mean);
    for(let i=0,o=0;i<z.length;i++)for(let k=0;k<out.length;k++)out[k]+=z[i]*W[o++];
    return out
   }
  }
 }
 return {create,recipe,written,skills,habits,through,quaternion,vector,moments,question,familiar,between,experts,POLISH}
})();
if(typeof module!=='undefined'&&module.exports)module.exports=Moves;
