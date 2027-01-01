/* A body to play with. It takes orders and shoves at any moment and has a pose ready for every picture.

     const kit = Steps.create(body), mind = Live.mind(kit, Reflexes.create(kit, file), Steps.gaits(table))
     const one = Live.player(kit, Live.here(mind))
     one.steer({x: 0, z: 1.4})             at every picture, from a stick or keys: where to, in metres a second
     one.steer({walk: 1.4, face: .5})      the same in other words: walk, run or stand, and where it should face
     one.shove({x: .6, z: 0})              metres a second for the whole body
     one.step(1 / 60)                      time passes
     one.pose()                            places and turns of its joints, or one.row() for a pose as in a clip
     one.leave()                           the mind forgets it

   The mind takes about a hundredth of a second for a reaction, so it can live in a thread of its own: Live.serve(self, mind)
   there, Live.call(worker) here in place of Live.here(mind). The body carries on until the answer comes. Many bodies can
   share a mind if each has its own id. Those with a higher rank are answered first, and a shove comes before an order.
   Angles are radians, z is ahead at 0 and x at a quarter turn. build_live.py puts all this into one file for a game. */
'use strict';
const Live=(()=>{
 const KNOT=3,BLOCKS=16,LAPS=KNOT*BLOCKS,F64=n=>new Float64Array(n),clamp=(v,a,b)=>Math.max(a,Math.min(b,v)),smooth=u=>u<=0?0:u>=1?1:u*u*(3-2*u),wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
 const near=(v,a,b)=>Math.round(20*clamp(v,a,b))/20,gear=o=>o.stand!==undefined?['stand',0]:o.walk?['walk',near(o.walk,.6,2.2)]:o.run?['run',near(o.run,1.8,5)]:null,finish=run=>{let s;while(!(s=run.next()).done);return s.value};
 const sound=o=>{for(const k in o)if(!Number.isFinite(o[k]))throw Error(`${k} must be a number, not ${o[k]}`);return o};

 // ---- the mind. Knows the movement of every body and answers what comes next. All that passes is plain numbers.
 // hurry: how much it prefers to do soon what it was told, see react() in reflexes.js.
 function mind(kit,reflexes,gaits,{hurry=10}={}){
  const all=new Map(),told=new Set(),{rests,engine:{nd,nc}}=kit,F32=v=>Float32Array.from(v);
  // The table holds every speed that gear() knows, so there is nothing to solve.
  const steadily=to=>kit.steadily(...to,{gaits,rough:true});
  // What a player has to know of a steady movement: two steps of it. Each is told only once.
  function steady(g){
   const name=g.kind+' '+g.speed;if(told.has(name))return {name};
   const control=F64(BLOCKS*nd),forces=F64(3*nc*LAPS);told.add(name);
   for(let p=0;p<BLOCKS;p++)g.pose(p,control,p*nd);for(let t=0;t<LAPS;t++)g.force(t,forces,3*nc*t);
   return {name,kind:g.kind,speed:g.speed,h:g.h(0),shift:2*g.speed*g.step,control:F32(control),forces:F32(forces)}
  }
  /* id: which body. add: it is new, and this is its place. leave: it is gone. order, push: what happened. patient: whoever steers will ask
     again anyway, so they get no answer rather than one that breaks the laws. at: when it should show, in frames of track
     number so many, the last one the player has heard of. */
  function* answer({id,add,leave,track=0,at=0,order=null,push=null,patient=false}){
   for(const o of [add,order,push])sound(o);
   if(add){
    const g=yield* steadily(gear(add)||['stand',0]),{x=0,z=0,face=0}=add;
    all.set(id,{m:kit.placed(g,face,x,z),g,tracks:[],gone:0});return {id,at:0,enter:0,after:{...steady(g),face,x,z}}
   }
   if(leave)all.delete(id);const s=all.get(id);if(!s)return {id};
   const to=order&&gear(order),b=to?yield* steadily(to):s.g;
   // By now other tracks may have been laid, so count in frames of the last one.
   for(const t of s.tracks.slice(Math.max(0,track-s.gone)))at=t.enter+Math.max(KNOT,at-t.at);
   let {m}=s,from=KNOT*Math.ceil(at/KNOT-1e-9);
   if(m.to!==undefined&&(from-KNOT>m.to||m.kind==='stand'&&from>=m.to))m=m.after;
   const still=rests(m),a=still||m.kind!=='stand'?m:{...m,speed:kit.speedAt(m,from)},facing=m.heading(from);
   // Whoever stops also stops turning, a little later.
   const turn=order?.face!==undefined?wrap(order.face-m.final):order?.turn??(b.kind==='stand'&&order?wrap(m.heading(from+12)-m.final):0);
   if(b===s.g&&Math.abs(turn)<.02&&!push)return {id};
   if(push?.x!==undefined||push?.z!==undefined){const {x=0,z=0,...more}=push,c=Math.cos(facing),n=Math.sin(facing);push={...more,front:n*x+c*z,side:c*x-n*z}}
   const r=yield* reflexes.react(a,b,still?0:from,{turn,push,hurry,tries:patient?2:3});if(patient&&(r.lacks.force>.02||r.lacks.slide>.3))return {id};
   const kept=kit.brief(r),{x,z,angle}=r.after.place,laid={at:still?at:from,enter:r.from},blows=[],blow=[0,0,0];
   if(r.hits)for(let t=r.from-KNOT;t<r.to;t++){r.shove(t,blow);blows.push(...blow)}while(blows.length&&!blows.at(-1))blows.pop();
   s.m=kept;s.g=b;s.tracks.push(laid);if(s.tracks.length>20){s.tracks.shift();s.gone++}
   return {id,...laid,to:r.to,last:kept.last,control:F32(kept.control.subarray(0,(kept.last+1)*nd)),clock:F32(kept.clock),turns:F32(kept.turns),forces:F32(r.forces),blows:F32(blows),
    after:{...steady(b),face:angle,x,z},way:r.name,tried:r.tried,force:r.lacks.force,slide:r.lacks.slide,dip:r.lacks.dip,steps:r.steps}
  }
  return {answer}
 }
 // A few reactions of nobody, so that the first real one is as quick as the rest.
 function warm(mind){
  let track=-1;const ask=q=>{const {at}=finish(mind.answer({id:0,track,at:60,...q}));if(at!==undefined)track++};
  ask({add:{}});for(const o of [{walk:1.4,face:.5},{run:3.4,face:0},{stand:1}]){ask({order:o});ask({push:{side:.3,front:.2}})}
 }
 /* Ways to ask it: in the same thread, or across. Questions wait in a line, the most urgent first. Each is put into words
    only when its turn has come, so that it speaks of that moment. By then it may be idle, and make() gives null. post: sends
    it. room: how many may be on their way at once. */
 function line(post,room=1){
  const wait=[];let open=0;
  function next(){
   while(open<room&&wait.length){
    const first=wait.reduce((b,w,i)=>w.rank>wait[b].rank?i:b,0),{make,hear}=wait.splice(first,1)[0],question=make();
    if(question){open++;post(question,answer=>{open--;hear(answer);next()})}
   }
  }
  return (make,hear,rank=0)=>{wait.push({make,hear,rank});next()}
 }
 const here=mind=>line((question,hear)=>hear(finish(mind.answer(question))));
 const listen=(port,hear)=>{if(port.on)port.on('message',hear);else port.onmessage=e=>hear(e.data)};                // in Node, or in a page
 function serve(port,mind){listen(port,({call,question})=>{let answer;try{answer=finish(mind.answer(question))}catch(e){answer={id:question.id,trouble:e.message}}port.postMessage({call,answer})})}
 function call(worker){
  const open=new Map();let n=0;listen(worker,({call,answer})=>{const hear=open.get(call);open.delete(call);hear(answer)});
  return line((question,hear)=>{open.set(++n,hear);worker.postMessage({call:n,question})},2)
 }

 // ---- the player. Knows nothing of forces, only which pose comes when.
 function player({engine,moves},ask,{id=0,place={},rank=0}={}){
  const {nd,nc}=engine,S=engine.state(1),ref=F64(9),q=F64(nd),one=F64(nd),known=ask.known??=new Map(),coming=[];
  // lead: how far ahead of time it asks, so that the answer is there when it is needed. clock: the seconds it has lived.
  // wish: what it was last told by the stick.
  let now=null,t=0,track=-1,slip=null,waiting=0,lead=.05,clock=0,asked=-1,news=null,wish=null,gone=false;
  const zero=m=>m.enter-KNOT,gait=m=>known.get(m.after.name),spin=(v,o,a)=>{const c=Math.cos(a),s=Math.sin(a),x=v[o],z=v[o+2];v[o]=c*x+s*z;v[o+2]=c*z-s*x};
  const length=(m,f)=>m.control&&f<m.to?m.clock[Math.max(0,f-zero(m))]:gait(m).h;
  // How long a frame lasts around this moment
  const pace=(m,t)=>{const f=Math.floor(t-.5),u=t-.5-f;return (1-u)*length(m,f)+u*length(m,f+1)};
  function facing(m,t){
   if(!m.control||t>=m.to)return m.after.face;
   const u=Math.max(0,t-zero(m)),i=Math.floor(u);return m.turns[i]+(u-i)*(m.turns[i+1]-m.turns[i])
  }
  // Control pose p, which may lie beyond the last one of this track
  function pose(m,p,out){
   const i=m.control?Math.max(0,p-zero(m)/KNOT):Infinity;
   if(i<=m.last)for(let k=0;k<nd;k++)out[k]=m.control[i*nd+k];
   else{const g=gait(m),{x,z,face}=m.after,w=Math.floor(p/BLOCKS),o=(p-w*BLOCKS)*nd;for(let k=0;k<nd;k++)out[k]=g.control[o+k];out[2]+=w*g.shift;spin(out,0,face);out[0]+=x;out[2]+=z}
  }
  // All numbers of the body at any moment, and the way it faces
  function look(m,t,out){
   const p=Math.floor(t/KNOT),u=t/KNOT-p,w=1-u;out.fill(0);
   [w*w*w/6,(3*u*u*u-6*u*u+4)/6,(3*w*w*w-6*w*w+4)/6,u*u*u/6].forEach((g,e)=>{pose(m,p+e,one);for(let k=0;k<nd;k++)out[k]+=g*one[k]});
   return facing(m,t)
  }
  function turnOver(){
   const m=coming.shift(),over=now?t-m.at:0;
   if(over>1){                                               // it came too late, so what the two differ by fades away
    const was=F64(nd),will=F64(nd),f0=look(now,t,was),f1=look(m,m.enter+over,will),rest=slip?1-smooth(slip.age/slip.lasts):0;
    slip={off:was.map((v,k)=>v-will[k]+(rest&&rest*slip.off[k])),face:wrap(f0-f1)+(rest&&rest*slip.face),age:0,lasts:.15}
   }
   now=m;t=m.enter+over;track++
  }
  function send(make,urgent){
   if(gone)return;let began,start;waiting++;
   ask(()=>{
    const question=make();if(!question){waiting--;return null}
    began=asked=clock;start=performance.now();return {id,track,at:now?t+lead/pace(now,t)+.5:0,...question}
   },m=>{
    waiting--;if(now)lead=Math.min(.3,Math.max(clock-began,.9*lead));if(m.trouble)console.warn('Ajian Motion:',m.trouble);if(!m.after)return;
    if(m.after.control)known.set(m.after.name,m.after);
    m.seconds=(performance.now()-start)/1000;coming.push(m);news=m;if(!now)turnOver()
   },rank+urgent)
  }
  // An order may be a velocity. Around 2 metres a second people change from a walk to a run.
  function plain(o){
   sound(o);if(o.x===undefined&&o.z===undefined)return o;
   const {x=0,z=0}=o,v=Math.hypot(x,z),face=Math.atan2(x,z);
   return v<.3?{stand:1}:v<(now&&gait(now).kind==='run'?1.9:2.1)?{walk:v,face}:{run:v,face}
  }
  // Is this anything new? About a little turn it does not ask all the time.
  function fresh(order){
   const g=gait(now),[kind,speed]=gear(order),off=order.face===undefined?0:Math.abs(wrap(order.face-now.after.face));
   return kind!==g.kind||Math.abs(speed-g.speed)>.07||off>(kind==='stand'?.4:clock<asked+.12?.3:.06)
  }
  const me={
   order(o){const order=plain(o);send(()=>({order}),.25)},
   shove(push){sound(push);send(()=>({push}),.5)},
   // Asks only if this is something new, and when the last answer has been taken up.
   steer(order){
    wish=plain(order);if(now&&!waiting&&!coming.length&&clock>=asked+.05&&fresh(wish))send(()=>fresh(wish)?{order:wish,patient:true}:null,0)
   },
   leave(){send(()=>({leave:true}),0);gone=true},
   step(dt){
    clock+=dt;if(slip&&(slip.age+=dt)>=slip.lasts)slip=null;
    while(dt>1e-9&&now){const part=Math.min(dt,.5*pace(now,t));t+=part/pace(now,t+.5*part/pace(now,t));dt-=part;while(coming.length&&t>=coming[0].at)turnOver()}
   },
   // P: where the joints are, three numbers each. R: how they are turned, nine each. C: the points of its soles.
   pose(){
    let face=look(now,t,q);
    if(slip){const u=1-smooth(slip.age/slip.lasts);for(let k=0;k<nd;k++)q[k]+=u*slip.off[k];face+=u*slip.face}
    const c=Math.cos(face),s=Math.sin(face);ref.set([c,0,s,0,1,0,-s,0,c]);engine.place(S,q,ref);return S
   },
   // The 207 numbers of a pose in a clip: where the hips are, then how every joint is turned.
   row(out=F64(207)){me.pose();return moves.row(S,0,[0,0],out)},
   // How the floor pushes at each of the points C, in body weights. Good for the sound of a step. A floor never pulls, so
   // the little that the solver may leave of that is cut off.
   floor(out=F64(3*nc)){
    const f=Math.floor(t),u=t-f,g=gait(now);out.fill(0);
    for(const [k,w] of [[f,1-u],[f+1,u]]){
     if(now.control&&k<now.to)for(let i=0;i<3*nc;i++)out[i]+=w*now.forces[3*nc*Math.max(0,k-zero(now))+i];
     else{const o=3*nc*((k%LAPS+LAPS)%LAPS);for(let i=0;i<nc;i++){const v=[0,1,2].map(e=>g.forces[o+3*i+e]);spin(v,0,now.after.face);for(let e=0;e<3;e++)out[3*i+e]+=w*v[e]}}
    }
    for(let i=0;i<3*nc;i+=3)if(out[i+1]<0)out.fill(0,i,i+3);
    return out
   },
   // What pushes it from outside at this moment: a force in body weights and the point of its chest where it acts, or null.
   blow(){
    const f=Math.floor(t),u=t-f,k=3*(f-zero(now)),v=[0,1,2].map(i=>(1-u)*(now.blows?.[k+i]||0)+u*(now.blows?.[k+3+i]||0));if(!v.some(x=>x))return null;
    const {P,R}=me.pose(),j=engine.body.names.indexOf('chest');return [...v,...[0,1,2].map(i=>P[3*j+i]+.08*R[9*j+3*i+1])]
   },
   // news: the last answer. Then what it is heading for.
   get news(){return news},get ready(){return !!now},get kind(){return gait(now).kind},get speed(){return gait(now).speed},get face(){return now.after.face},get facing(){return facing(now,t)}
  };
  sound(place);send(()=>({add:place}),.75);return me
 }
 return {mind,warm,line,here,serve,call,player}
})();
if(typeof module!=='undefined'&&module.exports)module.exports=Live;
