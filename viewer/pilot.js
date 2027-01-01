/* A body to steer by hand. Keys or the pad say where to, a drag from the body shoves it. Its mind works in a thread of
   its own, so no picture ever waits. The last minute is kept and can be saved as a clip. */
const Pilot=(()=>{
 const page=document.currentScript,TICK=1/60,TAIL=150,KEEP=3600,WALK=1.4,RUN=3.4,MOVES={KeyW:[0,1],ArrowUp:[0,1],KeyS:[0,-1],ArrowDown:[0,-1],KeyA:[-1,0],ArrowLeft:[-1,0],KeyD:[1,0],ArrowRight:[1,0]};

 // Who thinks: a helper, whose program is the solver as it stands in this page. Without threads the page does it itself.
 function hire({body,gaits,reflexes},kit,fail){
  const own=()=>Live.here(Live.mind(kit,Reflexes.create(kit,reflexes),Steps.gaits(gaits)));
  try{
   const code=page.text.split('/*SOLVER*/')[1]+`
    onmessage=({data})=>{const kit=Steps.create(data.body),mind=()=>Live.mind(kit,Reflexes.create(kit,data.reflexes),Steps.gaits(data.gaits));Live.warm(mind());Live.serve(self,mind())}`;
   const helper=new Worker(URL.createObjectURL(new Blob([code],{type:'text/javascript'})));
   helper.onerror=e=>{e.preventDefault();helper.terminate();fail(own())};helper.postMessage({body,gaits,reflexes});
   return Live.call(helper)
  }catch{return own()}
 }

 function create(files){
  const kit=Steps.create(files.body),{nj,nc}=kit.engine,held=new Set(),eye=[0,0],drift=[0,0],was=[0,0],row=new Float64Array(207),half=nc/2;
  let one,stick=null,clock=0,notes=0,tail,path,take,prints,down,blow;
  let ask=hire(files,kit,other=>{ask=other;begin()});
  function begin(){
   one?.leave();one=Live.player(kit,ask,{id:begin.count=(begin.count||0)+1});held.clear();stick=null;clock=notes=0;tail={poses:[],floor:[],shoves:[]};path=[];take={poses:[],floor:[],shoves:[]};prints=[];down=[0,0];blow=null;
   for(const v of [eye,drift,was])v.fill(0);if(one.ready)note()
  }
  // What a picture shows, sixty times a second: the pose, the push of the floor under each foot, and where the mass is.
  function note(){
   const S=one.pose(),f=one.floor(),floor=[],now=tail.poses.length?clock:0;one.row(row);
   for(let side=0;side<2;side++){
    let load=0;const push=[0,0,0],at=[0,0,0];
    for(let i=side*half;i<(side+1)*half;i++){const v=f[3*i+1];load+=v;for(let k=0;k<3;k++){push[k]+=f[3*i+k];at[k]+=v*S.C[3*i+k]}}
    floor.push(...push,...at.map(v=>load>1e-6?v/load:0));
    // A foot that takes the weight leaves a print, and it stays where it is.
    if(load>.45&&!down[side]){const mid=(a,b)=>[0,2].map(k=>.5*(S.C[3*(side*half+a)+k]+S.C[3*(side*half+b)+k])),h=mid(0,3),t=mid(2,5);prints.push({from:now,h,t});down[side]=1;if(prints.length>40)prints.shift()}
    if(load<.02)down[side]=0
   }
   const pose=Array.from(row,v=>Math.round(v*1e5)/1e5),sole=floor.map(v=>Math.round(v*1e4)/1e4);
   const hit=one.blow();if(!hit)blow=null;else{if(!blow){blow=[];for(const o of [tail,take])o.shoves.push({from:o.poses.length,rows:blow})}blow.push(hit.map(v=>Math.round(v*1e4)/1e4))}
   for(const [o,most] of [[tail,TAIL],[take,KEEP]]){
    o.poses.push(pose);o.floor.push(sole);
    if(o.poses.length>most){o.poses.shift();o.floor.shift();for(const s of o.shoves)s.from--;while(o.shoves[0]?.from<0)o.shoves.shift()}
   }
   path.push(Array.from(S.MC.subarray(0,3)));if(path.length>TAIL)path.shift();notes++
  }
  // Where to, as seen in the picture: to the right and away from the eye. A full push of the pad is a run.
  function wish(angle){
   let [x,y]=stick||[0,0],speed=Math.hypot(x,y);
   if(!stick){for(const k of held)if(MOVES[k]){x+=MOVES[k][0];y+=MOVES[k][1]}speed=x||y?held.has('ShiftLeft')||held.has('ShiftRight')?RUN:WALK:0}
   else speed=speed<.2?0:speed<.62?.7+2.9*(speed-.2):2.2+5.5*(Math.min(1,speed)-.62);
   const a=angle*Math.PI/180,v=Math.round(10*speed)/10/(Math.hypot(x,y)||1);
   return {x:v*(-Math.cos(a)*x-Math.sin(a)*y),z:v*(Math.sin(a)*x-Math.cos(a)*y)}
  }
  begin();
  return {
   begin,held,keys:MOVES,eye,row,
   set stick(v){stick=v},
   get seconds(){return clock},get ready(){return one.ready},get news(){return one.news},get tail(){return tail},get path(){return path},
   step(dt,angle){
    if(!one.ready)return;if(!tail.poses.length)note();
    one.steer(wish(angle));
    for(const end=clock+dt;clock<end;){const due=notes*TICK,to=Math.min(end,due);one.step(to-clock);clock=to;if(to===due)note()}
    // The eye travels along without the sway of the steps.
    const S=one.pose();one.row(row);
    if(dt>0)for(const [i,k] of [[0,0],[1,2]]){const x=S.MC[k];drift[i]+=Math.min(1,4*dt)*((x-was[i])/dt-drift[i]);was[i]=x;eye[i]+=dt*(drift[i]+2.5*(x-eye[i]))}
   },
   shove(x,z){one.shove({x,z})},
   clip(){const n=one.news;return {duration:(take.poses.length-1)*TICK,controller:'physics',poses:take.poses.slice(),floor:take.floor.slice(),shoves:take.shoves.map(s=>({...s,rows:s.rows.slice()})),move:{version:1,label:'Live',nowhere:{force:n?.force??0,twist:0}}}},
   // The floor, so that one sees it travel: dots that stay where they are, and the last prints of its feet.
   ground(c,point,pix){
    const R=3.4,D=.5,top=point([eye[0],0,eye[1]])[1]-.62*pix;c.save();                 // not up into the hills
    c.fillStyle='#165447';
    for(let i=Math.ceil((eye[0]-R)/D);i*D<=eye[0]+R;i++)for(let j=Math.ceil((eye[1]-R)/D);j*D<=eye[1]+R;j++){
     const far=Math.hypot(i*D-eye[0],j*D-eye[1])/R;if(far>=1)continue;
     const [x,y]=point([i*D,0,j*D]),up=Math.min(1,Math.max(0,(y-top)/(.25*pix)));if(!up)continue;
     c.globalAlpha=.34*(1-far*far)*up;c.beginPath();c.arc(x,y,(i%4||j%4?.009:.016)*pix,0,2*Math.PI);c.fill()
    }
    for(const {from,h,t} of prints){
     const age=clock-from,d=[t[0]-h[0],t[1]-h[1]],n=Math.hypot(...d)||1,f=[d[0]/n,d[1]/n],m=[h[0]+.5*d[0],h[1]+.5*d[1]];if(age>7)continue;
     c.globalAlpha=.3*(1-age/7);c.beginPath();
     for(let k=0;k<14;k++){const u=2*Math.PI*k/14,a=(.5*n+.045)*Math.cos(u),b=.046*(1+.16*Math.cos(u))*Math.sin(u);c.lineTo(...point([m[0]+a*f[0]+b*f[1],0,m[1]+a*f[1]-b*f[0]]))}
     c.closePath();c.fill()
    }
    c.restore()
   }
  }
 }

 // The pad: push it with a finger or the mouse, let go and it stands.
 function pad(pilot){
  const box=document.createElement('div'),knob=document.createElement('i');box.id='pad';box.append(knob);
  const move=e=>{const r=box.getBoundingClientRect(),x=2*(e.clientX-r.left)/r.width-1,y=1-2*(e.clientY-r.top)/r.height,n=Math.max(1,Math.hypot(x,y));pilot().stick=[x/n,y/n];knob.style.translate=`${x/n*r.width*.34}px ${-y/n*r.height*.34}px`};
  box.onpointerdown=e=>{box.setPointerCapture(e.pointerId);box.classList.add('held');move(e);e.preventDefault()};
  box.onpointermove=e=>{if(box.hasPointerCapture(e.pointerId))move(e)};
  box.onlostpointercapture=()=>{pilot().stick=null;knob.style.translate='';box.classList.remove('held')};
  return box
 }
 return {create,pad}
})();
