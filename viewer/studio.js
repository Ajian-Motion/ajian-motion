(()=>{
'use strict'
const $=s=>document.getElementById(s),all=q=>Array.from(document.querySelectorAll(q));
const {add,sub,mul,dot,unit,cross,inv,qm,rotate,sample}=Geometry;
const AC02_FILE="";
const {rig,entries,terms,asset,model}=LIBRARY,canvas=$('gl'),floor=$('floor'),ctx=floor.getContext('2d');
let data,now,actor=null,playing=true,loop=true,angle=0,pitch=.1,zoom=1,fraction=0,rank=21,network,draws=0,then=0,busy=false;
let timer,closeUp=false,kitchenSource,chef,cooking=false,cutError=false,cutCount=0;
const kitchenCanvas=$('cutting');
const localeNames={zh:'zh-CN',ja:'ja',en:'en'};
const storage={
 get(key){try{return localStorage.getItem('ajian-motion:'+key)}catch{return null}},
 put(key,value){try{localStorage.setItem('ajian-motion:'+key,value);return true}catch{return false}},
 drop(key){try{localStorage.removeItem('ajian-motion:'+key)}catch{}}
};
const preferred=new URLSearchParams(location.search).get('lang')||storage.get('language')||'en';
let lang=['ja','zh'].includes(preferred.slice(0,2))?preferred.slice(0,2):'en';
const tr=key=>LIBRARY.locales[lang]?.[key]??key;
let accepted=storage.get('consent')===LIBRARY.agreementId,showRig=true;
let portraits=null;
const skeleton=StageArt.space(rig),dialog=$('license');
let lab=null,centre=null,settings=null,layer='physics',asked=false,arrows=true,owed=false,held=false,stage=null,grasp=null,ready=null,eager=0,pilot=null;
const fmt=n=>String(n).padStart(2,'0');
const buttons=new Map();
function filterMenu(){
 const q=$('filter').value.trim().toLowerCase();
 let visible=0;
 for(const entry of entries){
  const el=buttons.get(entry.id);
  const match=[fmt(entry.number),tr(entry.title),entry.title,entry.id].some(s=>s.toLowerCase().includes(q));
  el.hidden=!match;if(match)visible++
 }
 for(const title of all('#menu h3')){
  title.hidden=!entries.some(entry=>entry.solver===title.dataset.group&&!buttons.get(entry.id).hidden)
 }
 $('noResults').hidden=visible>0;
 $('counter').textContent=visible
}
function localizeUI(){
 document.documentElement.lang=localeNames[lang];
 document.title='Ajian Motion · '+tr('Selected motions');
 $('language').value=lang;$('uiLanguage').value=lang;
 for(const el of all('[data-text]'))el.textContent=tr(el.dataset.text);
 for(const el of all('[data-aria]')){
  const label=tr(el.dataset.aria);el.setAttribute('aria-label',label);el.title=label
 }
 for(const id of ['save','import']){
  $(id).setAttribute('aria-label',$(id).textContent);$(id).title=$(id).textContent
 }
 $('filter').placeholder=tr('Search motions');
 $('filter').setAttribute('aria-label',tr('Search motions'));
 for(const e of entries)buttons.get(e.id).querySelector('.motionName').textContent=tr(e.title);
 filterMenu();
 $('play').setAttribute('aria-label',tr(playing?'Pause':'Play'));
 $('play').title=tr(playing?'Pause':'Play');
 if(now)refreshLabels(now)
}

function prepareCuts(){
 if(!kitchenSource||chef||cooking||cutError)return;
 cooking=true;notify(tr('Preparing the cutting board…'),0);
 Cutting.make(kitchenCanvas,kitchenSource,LIBRARY.cuttingShaders,bytes).then(render=>{
  chef=render;kitchenSource=null;cooking=false;$('toast').hidden=true;then=0;draw()
 }).catch(err=>{cutError=true;cooking=false;notify(err.message,0);console.error(err)})
}
function notify(s,delay=4500){clearTimeout(timer);$('toast').textContent=s;$('toast').hidden=false;if(delay)timer=setTimeout(()=>$('toast').hidden=true,delay)}
function bytes(encoded){
 return Uint8Array.fromBase64?Uint8Array.fromBase64(encoded):Uint8Array.from(atob(encoded),x=>x.charCodeAt(0))
}
const gl=canvas.getContext('webgl2',{alpha:true,antialias:true,powerPreference:'high-performance',preserveDrawingBuffer:true});
const geometry=gl?Geometry.webgl(gl):null;
const button=(el,value)=>el.setAttribute('aria-pressed',value?'true':'false');
const fixed=(t)=>t.toFixed(2);
function setPlaying(b){
 if(b&&fraction>=1)fraction=0;
 playing=b;then=0;
 $('play').innerHTML='<svg viewBox="0 0 16 16"><path d="'+(b?'M3 1h4v14H3zM10 1h4v14h-4z':'M3 1L15 8 3 15Z')+'"/></svg>';
 $('play').setAttribute('aria-label',tr(b?'Pause':'Play'));
 $('play').title=tr(b?'Pause':'Play');document.body.classList.toggle('running',playing)
}
function reconstruct(entry){
 if(entry.solver==='live')return {...entry.track,live:true,move:{nowhere:{force:null}}};
 if(!entry.cards)return entry.track;
 if(!network){
  const raw=bytes(model.weights);
  if(raw.byteLength!==4*model.count)throw Error(tr('Incomplete synthetic model'));
  network=PhaseNetwork.create(PhaseNetwork.load(model.names,new Float32Array(raw.buffer,raw.byteOffset,model.count)))
 }
 const card=entry.cards[rank],n=Math.round(card.duration*60)+1;
 const result=Rebuild63.create(rig,card,network).bake(n);
 if(result.length!==207*n||!result.every(Number.isFinite))throw Error(tr('Reconstruction failed'));
 return {duration:card.duration,controller:'6.3',inputTicks:card.grid,poses:Array.from({length:n},(_,i)=>Array.from(result.subarray(i*207,(i+1)*207))),props:entry.props}
}
// Follow ground travel on both axes, averaging out the step-to-step hip sway.
// Older motion and scene files keep their original framing.
function pathCamera(clip){
 const thrown=clip.move?.version===1;
 if(clip.stride?.version!==1&&!thrown)return null;
 const rows=clip.poses,n=rows.length;
 const r=Math.min(thrown?60:18,Math.max(1,Math.round((thrown?.4:.2)*(n-1)/clip.duration)));
 const pred=(i,j)=>{
  if(i<0)return rows[0][j]+i*(rows[Math.min(r,n-1)][j]-rows[0][j])/Math.min(r,n-1);
  if(i>=n)return rows[n-1][j]+(i-n+1)*(rows[n-1][j]-rows[Math.max(0,n-1-r)][j])/Math.min(r,n-1);
  return rows[i][j]
 };
 return rows.map((_,i)=>{
  let x=0,z=0,weight=0;
  for(let k=-r;k<=r;k++){
   const w=1+Math.cos(Math.PI*k/(r+1));
   x+=w*pred(i+k,0);z+=w*pred(i+k,2);weight+=w
  }
  return [x/weight,thrown?1.08:.845,z/weight]
 })
}
let followPath=null;
// The three locomotion entries own their variants. Keep the original menu
// numbers and let the JSON download and prompt follow the selected motion.
const variantButtons=all('#strideBar [data-travel]');
let travel='straight';
function applyVariant(entry,mode){
 const active=entry.solver==='gait' && entry.turnTracks;
 $('strideBar').hidden=!active&&!entry.skill;
 $('strideBar').querySelector('.segmented').hidden=!active;
 if(!active)return entry;
 travel=mode;
 for(const b of variantButtons)button(b,b.dataset.travel===mode);
 if(mode==='straight')return entry;
 const track=entry.turnTracks[mode];
 return {...entry,track,angle:mode==='right'?32:-32}
}
for(const b of variantButtons)b.onclick=()=>{
 if(!now?.turnTracks)return;
 const entry=entries.find(x=>x.id===now.id);
 assign(entry,false,b.dataset.travel)
};
function promptFor(entry){
 // Only bundled numerical recipes can contribute command arguments.
 if(entry.skill){
  const usual=kitOf(entry).skills[entry.skill].settings,{seed,gravity,...own}=settings;
  const set=Object.keys(own).filter(k=>own[k]!==(entry.settings[k]??usual[k][2])).map(k=>k+'='+own[k]);
  if(gravity!==undefined&&gravity!==(entry.settings.gravity??9.81))set.push('gravity='+gravity);
  const cmd='python motion.py --example '+entry.id+(set.length?' --set '+set.join(' '):'')+' --seed '+seed;
  return tr('Motion prompt').replace('{cmd}',cmd)
 }
 const a=entry.track.stride;
 const cmd='python motion.py --example '+a.kind+' --speed '+a.speed+
    ' --seconds '+a.seconds+' --turn '+a.turn+' --seed '+a.seed;
 return tr('Motion prompt').replace('{cmd}',cmd)
}
$('copyMotion').onclick=async()=>{
 if(!now?.turnTracks&&!now?.skill)return;
 const words=promptFor(now);
 try{
  await navigator.clipboard.writeText(words);
  notify(tr('Prompt copied'),2200)
 }catch{
  // Offline file viewers sometimes disable the clipboard.
  const d=$('promptFallback');
  $('promptWords').value=words;d.showModal();$('promptWords').focus();$('promptWords').select()
 }
};
$('closePrompt').onclick=()=>$('promptFallback').close();
function assign(entry,keep=false,mode='straight'){
 entry=applyVariant(entry,mode);
 data=reconstruct(entry);now=entry;closeUp=false;cutCount=0;
 openLab(entry);show(data);
 if(!keep){angle=entry.angle??32;pitch=usualPitch();zoom=usualZoom();fraction=0;setPlaying(true)}
 if(!cooking)$('toast').hidden=true;
 document.querySelector('.modes').hidden=!entry.cards;
 for(let b of all('[data-count]'))button(b,+b.dataset.count===rank);
 for(const [id,b] of buttons)button(b,id===entry.id);
 const selected=buttons.get(entry.id);
 if(selected&&!keep)selected.scrollIntoView({block:'nearest',inline:'nearest'});
 updateView();then=0
}
// Everything that follows from the poses of the shown clip.
const usualZoom=()=>data.live?.68:data.move?.version===1?.8:1,usualPitch=()=>data.live?.36:data.kitchen?.22:.11;
function show(clip){
 // Another way to step can make a journey longer or shorter. The picture stays at the same second.
 if(data?.move?.chose&&clip.move?.chose&&clip!==data)fraction=Math.min(1,fraction*data.duration/clip.duration);
 data=clip;followPath=pathCamera(clip);weighed=null;
 centre=clip.move?.version===1?lab.weigh(clip.poses,skeleton):null;
 if(actor)actor.set(clip);
 if(!centre)return;
 $('lab').classList.toggle('solving',!!clip.solving&&layer==='physics');
 gauge();
 if(owed&&!clip.solving)save()
}
function gauge(){
 const force=data?.move?.nowhere.force;               // unknown while a slider moves and until the solver starts
 if(!Number.isFinite(force)){$('lack').textContent='…';return}
 $('lack').textContent=tr('{n} body weights').replace('{n}',force<.1?force.toFixed(3):force.toFixed(2));
 $('gauge').style.width=Math.max(1.5,100*Math.min(1,Math.sqrt(force)))+'%';
 $('lab').classList.toggle('honest',force<.02)
}
// The panel of a physics move: one slider for every setting of its skill.
const units={height:' m',travel:' m',twist:'°',turn:'°',direction:'°',speed:' m/s',strength:' m/s',steps:''},steps={height:.01,travel:.05,tuck:.05,arms:.05,twist:15,turn:15,gravity:.01};
const worlds={1.62:'Moon',3.71:'Mars',8.87:'Venus',9.81:'Earth'};
const reading=(k,v)=>k==='gravity'?v.toFixed(2)+(worlds[v]?' · '+tr(worlds[v]):' m/s²'):k in units?(units[k]==='°'||k==='steps'?v:v.toFixed(2))+units[k]:Math.round(100*v)+'%';
// Moves of the whole body come from one kit, orders for the legs from the other.
const kitOf=entry=>(entry.skill?entry.skill in Steps.skills:entry.recipe?.orders)?Steps:Moves;
function openLab(entry){
 const move=entry.solver==='physics',live=entry.solver==='live';
 document.body.classList.toggle('live',live);
 if(owed)$('toast').hidden=true;
 lab?.stop();clearTimeout(eager);asked=owed=held=false;$('lab').hidden=!move&&!live;
 if(live){openPlay();return}
 if(!move&&entry.track?.move?.version!==1)return;
 lab??=MoveLab.create({body:LIBRARY.body,experts:LIBRARY.moves,gaits:LIBRARY.gaits,reflexes:LIBRARY.reflexes});
 if(!move)return;
 layer='physics';settings=null;$('dials').replaceChildren();
 if(entry.skill){
  const kit=kitOf(entry),{side,settings:own}=kit.skills[entry.skill],ranges=kit===Moves?{...own,gravity:[1.6,15,9.81]}:own;
  settings={seed:entry.settings.seed};
  for(const k in ranges){
   const [least,most,usual,grain]=ranges[k],start=settings[k]=entry.settings[k]??usual,dial=document.createElement('label'),name=document.createElement('span'),value=document.createElement('output'),slider=document.createElement('input');
   name.dataset.text=k==='travel'?(side==='travel'?'To the side':'Forward'):k[0].toUpperCase()+k.slice(1);name.textContent=tr(name.dataset.text);
   Object.assign(slider,{type:'range',min:least,max:most,step:grain||steps[k]});slider.value=start;
   const write=()=>{value.textContent=reading(k,settings[k]);slider.style.setProperty('--progress',100*(settings[k]-least)/(most-least)+'%')};
   slider.oninput=()=>{
    let v=slider.valueAsNumber;
    if(k==='gravity')v=+(Object.keys(worlds).find(w=>Math.abs(w-v)<.16)??v);
    settings[k]=Math.max(least,Math.min(most,+v.toFixed(2)));write();asked=true
   };
   slider.dataset.rewrite='';slider.rewrite=write;write();
   dial.append(name,value,slider);$('dials').append(dial)
  }
 }
 $('take').hidden=!entry.skill;
 if(kitOf(entry)===Steps)eager=setTimeout(prepare,400);
 markLayer()
}
// A body to steer. The pad takes the place of the sliders.
function openPlay(){
 const {body,gaits,reflexes}=LIBRARY;
 if(pilot)pilot.begin();else pilot=Pilot.create({body,gaits,reflexes});
 layer='physics';settings=null;$('dials').replaceChildren(Pilot.pad(()=>pilot));$('take').hidden=true;$('ways').hidden=true;heard=null
}
let heard=null;
function answered(){
 const n=pilot.news;if(!n||n===heard||n.force===undefined)return;
 heard=n;data.move.nowhere.force=n.force;gauge();$('thought').textContent=tr('{n} ms').replace('{n}',Math.max(1,Math.round(1e3*n.seconds)));
 listWays(n.tried.map(w=>[w.way,w.cost]))
}
function markLayer(){for(const b of all('[data-layer]')){button(b,b.dataset.layer===layer);if(b.dataset.layer==='network')b.hidden=!(now?.skill&&lab.knows(now.skill))}}
function askLab(){
 asked=false;
 const kit=kitOf(now),clip=lab.ask(now.skill?kit.recipe(now.skill,settings):kit.written(now.recipe),layer,held);
 if(clip){show(clip);refreshLabels(now);if(held)release()}else{data={...data,solving:true};$('lab').classList.toggle('solving',layer==='physics')}
}
for(const b of all('[data-layer]'))b.onclick=()=>{layer=b.dataset.layer;markLayer();asked=true};
$('take').onclick=()=>{settings.seed=(settings.seed||0)%999+1;asked=true};
$('arrows').onclick=()=>{arrows=!arrows;button($('arrows'),arrows);draw()};
$('fold').onclick=()=>{const open=$('lab').classList.toggle('folded')===false;$('fold').setAttribute('aria-expanded',open);if(data)draw()};
if(matchMedia('(max-width:850px)').matches)$('fold').onclick();
// A few milliseconds between two pictures. The movement settles while it plays.
function labour(){
 if(asked)askLab();
 else if(lab?.busy){const clip=lab.work(playing?9:14);if(!clip)return;show(clip);if(clip.move.chose)refreshLabels(now);if(held&&!clip.solving)release()}
 else return;
 draw()
}
// The ways a journey could have gone on, for the order that runs at this moment: the chosen one, then the dearer ones.
let weighed=null;
function showWays(){
 const all=data.move?.chose||[],time=fraction*data.duration,i=Math.max(0,all.findLastIndex(e=>e.at<=time+1e-3)),e=all[i],box=$('ways');
 if(!e?.tried.length){if(!data.solving)box.hidden=true;return}                     // while it thinks, the last answer stays
 box.hidden=false;if(weighed===i)return;
 weighed=i;listWays(e.tried)
}
function listWays(tried){
 const box=$('ways'),least=tried[0][1],worst=Math.max(.5,...tried.map(w=>w[1]-least));box.hidden=false;
 box.querySelector('ol').replaceChildren(...tried.map(([way,cost],k)=>{
  const row=document.createElement('li'),name=document.createElement('span'),bar=document.createElement('i'),n=way.match(/\d+/)?.[0],text=way.replace(/\d+ steps?/,'{n} steps');
  name.textContent=tr(text[0].toUpperCase()+text.slice(1)).replace('{n}',n).replace(/\b1 steps/,'1 step');
  bar.style.width=k?Math.max(3,100*Math.min(1,(cost-least)/worst))+'%':0;row.className=k?'':'taken';row.append(name,bar);return row
 }))
}
// Whoever opens such a journey may shove the body soon, so the helpers work out the way up to there in the background.
function prepare(){if(!data.live&&ready!==data&&!lab.busy&&!asked){ready=data;lab.prepare(journeyOf(now))}}
// Shoving by hand: press on the body, drag, let go. It answers by reflex, so time goes on at once.
const spot=e=>{const r=canvas.getBoundingClientRect();return [(e.clientX-r.left)*stage.ratio,(e.clientY-r.top)*stage.ratio]};
function touches(e){
 if(!stage||now?.solver!=='live'&&(now?.solver!=='physics'||kitOf(now)!==Steps||lab.busy||asked))return false;
 const p=spot(e);
 return stage.trunk.some((b,i,all)=>{
  if(!i)return false;
  const a=all[i-1],u=[b[0]-a[0],b[1]-a[1]],v=[p[0]-a[0],p[1]-a[1]],k=Math.max(0,Math.min(1,(u[0]*v[0]+u[1]*v[1])/(u[0]*u[0]+u[1]*u[1]||1)));
  return Math.hypot(v[0]-k*u[0],v[1]-k*u[1])<.15*stage.pix
 })
}
// Across the picture is to the side, up the picture is away from the eye. A metre is a shove of 1.5 m/s.
const journeyOf=entry=>entry.skill?Steps.recipe(entry.skill,settings):Steps.written(entry.recipe);
function aimed(){const d=grasp.to.map((v,i)=>1.5*(v-grasp.from[i])/stage.pix),n=Math.hypot(...d);return d.map(v=>v*Math.min(1,1.4/(n||1)))}
function shove(){
 const [x,y]=aimed(),{rightV:[a,,b],facing:[c,d]}=stage,east=a*x+b*y,south=b*x-a*y;
 if(data.live){pilot.shove(east,south);return}
 const round=v=>+v.toFixed(2),{seed}=data.move;
 const orders=Steps.shoved(journeyOf(now).orders,data,fraction*data.duration,{front:round(east*c+south*d),side:round(east*d-south*c)});
 const title='Shoved by hand';
 assign({...now,title,skill:undefined,settings:undefined,move:undefined,recipe:{label:title,...(seed===undefined?{}:{seed}),orders},track:data},true);
 asked=held=true
}
function release(){held=false;fraction=data.move.chose.at(-1).at/data.duration;setPlaying(true)}
function menuArt(){
 for(const e of entries){
  if(!e.track)continue;
  StageArt.stamp(buttons.get(e.id).querySelector('canvas'),e,rig,skeleton,!showRig&&portraits?.get(e.id))
 }
}
function updateView(){
 const chop=!!data.kitchen&&!showRig;
 kitchenCanvas.hidden=!chop;
 $('detail').hidden=!chop;
 $('land').hidden=$('scenery').getAttribute('aria-pressed')!=='true';
 button($('load'),!showRig);button($('rigView'),showRig);
 if(chop)prepareCuts();
 refreshLabels(now);draw()
}
function refreshLabels(entry){
 const chop=!!data.kitchen&&!showRig;
 $('character').textContent=showRig?tr('51 joints'):tr('Ajian   /   Non-commercial');
 $('detail').textContent=closeUp?tr('Overview'):tr('Hands');
 $('title').textContent=entry.solver==='local'?entry.title:tr(entry.title);
 $('clipId').textContent=entry.number?fmt(entry.number):data.live?tr('Live'):'JSON';
 $('kind').textContent=tr(({live:'Physics',poses:'6.3 reconstruction',gait:'Locomotion',physics:'Physics',clip:'Motion template',local:'Local JSON'})[entry.solver])+(entry.skill&&settings.seed?'  ·  '+tr('Take {n}').replace('{n}',settings.seed):'');
 for(const s of all('[data-rewrite]'))s.rewrite();
 gauge();
 const speed=Math.round((data.poses.length-1)/data.duration);
 $('subtitle').textContent=data.live?tr('Solved while you play'):fixed(data.duration)+' s  ·  '+data.poses.length+tr(' frames')+'  ·  '+speed+' fps';
 $('length').textContent=fixed(data.duration)+' s';
 $('caption').textContent=entry.cards?tr('Key poses')+'  ·  '+rank:entry.solver==='gait'?tr('Procedural gait'):entry.solver==='physics'||data.live?tr('Solved from the laws of motion'):entry.solver==='clip'?tr('Editable motion track'):tr('Imported motion');
 $('note').textContent=entry.cards?tr('Change how many poses guide the reconstruction. Duration stays fixed.'):data.live?tr('Steer with the arrow keys or WASD and hold Shift to run, or push the pad. Drag from the body to shove it at any moment.'):entry.solver==='physics'?tr(kitOf(entry)===Steps?'The body tries several ways to step and takes the one that costs it least. Drag from the body to shove it.':'A real body can only push on the floor. The bar shows what a move would need beyond that.'):tr('Orbit and zoom');
 if(chop)$('note').textContent=tr('Select Hands for a close view. Press space to pause, then use comma or period to step through the cut.');
 if(chop)$('caption').textContent=tr('Wrist-led cuts')+'   ·   '+cutCount+' / 7';
}
function viewCharacter(cfg,assets){
 const bind=cfg.rig.b.map(r=>unit(r.slice(5)));
 if(!rig.ids.every((j,i)=>cfg.rig.ids[i]===j&&cfg.rig.b[j][1]===rig.parent[j]))throw Error(tr('Unexpected rig version'));
 cfg.clips={take:{frames:2,sec:1,props:{}}};
 assets.pose_take=new Float32Array(442);
 const engine=motionLab(cfg,assets),render=renderLab(gl,cfg,assets,engine);
 return {
  set(track){
   // Express the neutral local rotations in the selected character's bind frames.
   const a=new Float32Array(221*track.poses.length);
   track.poses.forEach((row,n)=>{
    const o=221*n;a.set(row.slice(0,3),o);
    rig.ids.forEach((j,i)=>{
     const b=3+i*4,q=unit(qm(inv(bind[rig.parent[j]]),qm(row.slice(b,b+4),bind[j])));
     if(n>0&&dot(q,a.subarray(o+b-221,o+b-217))<0)q.forEach((v,k)=>q[k]=-v);
     a.set(q,o+b)
    });
    a.set(track.kitchen?track.kitchen.channels.slice(n*14,n*14+14):[0,0,0,0,0,.025,.15,-1,-1,0,0,0,0,1],o+207)
   });
   Object.assign(engine.streams.take,{frames:track.poses.length,sec:track.duration,arr:a})
  },
  native(){return engine.streams.take.arr},
  paint(view,time){const scene=engine.pose('take',time);render(scene,view);return scene}
 }
}
function draw(){
 if(!data)return;
 const W=canvas.width,H=canvas.height;
 if(!W||!H)return;
 ctx.clearRect(0,0,W,H);
 if(gl){
  gl.viewport(0,0,W,H);gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT)
 }
 if(data.kitchen&&!showRig){
  if(!chef){prepareCuts();return}
  cutCount=chef(data,actor.native(),fraction,angle,pitch,zoom,closeUp);
  $('caption').textContent=tr('Wrist-led cuts')+'   ·   '+cutCount+' / 7';
 }else{
  const row=sample(data.poses,fraction),a=angle*Math.PI/180;
  const V=[Math.sin(a)*Math.cos(pitch),Math.sin(pitch),Math.cos(a)*Math.cos(pitch)],rightV=[-Math.cos(a),0,Math.sin(a)],upV=cross(rightV,V);
  const ratio=H/Math.max(1,canvas.clientHeight),small=canvas.clientWidth<660;
  const panel=small&&!$('lab').hidden?$('lab').offsetHeight+68:0;                // on a phone it lies below the body
  const bottom=panel?Math.min(panel*ratio,.55*H):Math.min(66*ratio,.19*H),top=Math.min((small?91:16)*ratio,.23*H);
  const pix=Math.min(W/1.8,(H-bottom-top)/1.93)*zoom;
  const center=add(data.live?[pilot.eye[0],.94,pilot.eye[1]]:followPath?sample(followPath,fraction):[row[0]*.76,.845,row[2]],upV,(top-bottom)*.48/pix);
  const view={V,rightV,upV,center,scale:[2*pix/W,2*pix/H]};
  const point=p=>{const u=sub(p,center);return [W/2+pix*dot(u,rightV),H/2-pix*dot(u,upV)]};
  const scene=showRig?skeleton(row):actor.paint(view,fraction*data.duration);
  const footprint=[row[0],0,row[2]];
  const [cx,cy]=point(footprint);
  const shadow=(v,w,h,alpha)=>{
   const [x,y]=point(v);ctx.save();ctx.translate(x,y);ctx.scale(w*pix,h*pix);
   const grad=ctx.createRadialGradient(0,0,0,0,0,1);grad.addColorStop(0,'rgba(40,69,57,'+alpha+')');grad.addColorStop(1,'rgba(40,69,57,0)');
   ctx.fillStyle=grad;ctx.fillRect(-1,-1,2,2);ctx.restore()
  };
  ctx.save();
  ctx.translate(cx,cy);
  ctx.scale(pix,Math.max(.095,Math.abs(Math.sin(pitch)))*pix);
  for(const r of [.73,.81]){
   ctx.beginPath();ctx.arc(0,0,r,0,Math.PI*2);ctx.strokeStyle=r===.73?'#55796236':'#5b856429';
   ctx.lineWidth=.0035;ctx.stroke()
  }
  ctx.restore();
  if(data.live)pilot.ground(ctx,point,pix);
  shadow(footprint,.67,.098,.18);
  for(const j of [71,85]){
   const f=showRig?scene.P[j]:scene.bone(j);shadow([f[0],0,f[2]],.21,.039,.27*Math.max(0,1-(f[1]-.078)*6))
  }
  if(showRig)StageArt.diagram(ctx,rig,scene,point,pix);
  const at=j=>showRig?scene.P[j]:scene.bone(j),across=[33,83].map((j,i)=>{const v=sub(at(j),at([7,69][i])),n=Math.hypot(v[0],v[2]);return [v[0]/n,v[2]/n]});
  const wide=across[0].map((v,i)=>v+across[1][i]),n=Math.hypot(...wide);                              // the way it faces, from shoulders and hips
  stage={ratio,pix,rightV,facing:[-wide[1]/n,wide[0]/n],trunk:[1,3,5].map(j=>point(at(j)))};
  if(data.live&&pilot.path.length){answered();if(arrows)MoveLab.paint(ctx,point,pix,{...pilot.tail,duration:pilot.path.length/60},pilot.path,1)}
  else if(centre&&arrows)MoveLab.paint(ctx,point,pix,data,centre,fraction);
  if(grasp){
   const from=stage.trunk[1],v=aimed(),to=from.map((p,i)=>p+v[i]*pix/1.5),size=13*ratio;
   MoveLab.dart(ctx,from,to,.034*pix);ctx.font='600 '+size+'px system-ui,sans-serif';ctx.fillStyle='#2f62a8';ctx.textAlign=v[0]<0?'right':'left';
   ctx.fillText(reading('strength',Math.hypot(...v)),to[0]+(v[0]<0?-1:1)*.7*size,to[1]+.35*size)
  }
  if(centre)showWays();
  if(geometry)geometry(view,data.props,fraction)
 }
 const percent=Math.round(fraction*10000);
 $('seek').value=percent;$('seek').style.setProperty('--progress',percent/100+'%');
 $('elapsed').textContent=fixed(data.live?pilot.seconds:fraction*data.duration);
 for(const b of all('[data-camera]'))button(b,Math.abs((angle-Number(b.dataset.camera))%360)<.5);
 draws++
}
function fitCanvas(c,s){
 const w=Math.round(c.clientWidth*s),h=Math.round(c.clientHeight*s);
 if(c.width===w&&c.height===h)return false;
 c.width=w;c.height=h;return true
}
function resize(){
 const s=Math.min(devicePixelRatio||1,2);
 const w=Math.round(canvas.clientWidth*s),h=Math.round(canvas.clientHeight*s);
 for(const c of [canvas,floor,kitchenCanvas]){
  if(w&&h&&(c.width!==w||c.height!==h)){c.width=w;c.height=h}
 }
 if(fitCanvas($('land'),s))StageArt.landscape($('land'));
 draw()
}
function frame(t){
 if(!document.hidden&&!dialog.open&&!busy)labour();
 if(playing&&data&&(showRig||!data.kitchen||chef)&&!document.hidden&&!dialog.open&&!busy){
  const dt=then?Math.min(.12,(t-then)*.001)*Number($('speed').value):0;
  if(data.live){pilot.step(dt,angle);if(pilot.ready){data.poses=[pilot.row,pilot.row];actor?.set(data)}}
  else fraction+=dt/data.duration;
  if(fraction>=1){if(loop)fraction%=1;else{fraction=1;setPlaying(false)}}
  draw()
 }
 then=t;requestAnimationFrame(frame)
}

function showTerms(){
 $('terms').textContent=terms[lang].replace(/^#+ /gm,'').replaceAll('**','');
 $('terms').scrollTop=0;
 $('acceptRow').hidden=accepted;
 $('cancel').textContent=tr(accepted?'Close':'Only view skeleton');
 $('browse').textContent=tr(accepted?'Forget on this device':AC02_FILE?'Start with Ajian':'Choose .ajian file');
 $('browse').disabled=busy||(!accepted&&!$('consent').checked);
 $('hint').textContent=tr(accepted?'Already confirmed':AC02_FILE?'Remember choice':'Choose the character locally')
}
function openLicense(){
 $('consent').checked=false;$('feedback').textContent='';
 $('fullTerms').open=accepted;showTerms();dialog.showModal();dialog.scrollTop=0
}
function selectCharacter(){
 if(busy)return;
 if(!accepted){openLicense();return}
 if(actor){showRig=false;closeUp=false;menuArt();updateView();return}
 if(!gl){notify(tr('Enable WebGL 2 in a current desktop browser, then reopen this file.'),0);return}
 if(!AC02_FILE){$('actorFile').click();return}
 notify(tr('Checking the local file…'),0);
 // Allow the UI to paint before decoding the embedded, local-only file.
 requestAnimationFrame(()=>{
  try{loadCharacter(new File([bytes(AC02_FILE)],asset.name))}
  catch(err){notify(err.message)}
 })
}
$('licenseLink').onclick=openLicense;
$('load').onclick=selectCharacter;
$('rigView').onclick=()=>{
 showRig=true;closeUp=false;menuArt();updateView();
 if(!cooking)$('toast').hidden=true
};
$('language').onchange=$('uiLanguage').onchange=e=>{
 lang=e.target.value;storage.put('language',lang);localizeUI();
 if(dialog.open)showTerms();
};
$('cancel').onclick=()=>{
 if(!accepted)storage.put('skeletonOnly',LIBRARY.agreementId);
 dialog.close()
};
$('consent').onchange=()=>{$('browse').disabled=busy||!$('consent').checked};
$('browse').onclick=()=>{
 if(!dialog.open||busy)return;
 if(accepted){
  storage.drop('consent');storage.drop('skeletonOnly');
  location.reload();return
 }
 if(!$('consent').checked)return;
 accepted=true;
 storage.drop('skeletonOnly');
 const saved=storage.put('consent',LIBRARY.agreementId);
 dialog.close();selectCharacter();
 if(!saved)notify(tr('Session only'))
};
$('actorFile').onchange=e=>{const f=e.target.files[0];e.target.value='';loadCharacter(f)};
async function loadCharacter(f){
 if(!f||busy||!accepted)return;
 busy=true;$('load').disabled=true;$('rigView').disabled=true;
 try{
  notify(tr('Checking the local file…'),0);
  if(f.size!==asset.size)throw Error(tr('Select the Ajian-AC02.ajian file from this release.'));
  if(!crypto.subtle)throw Error(tr('This browser cannot verify the file. Use a recent Chrome or Edge.'));
  const raw=await f.arrayBuffer();
  const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',raw)),x=>x.toString(16).padStart(2,'0')).join('');
  if(hash!==asset.sha256)throw Error(tr('The file does not match this release.'));
  const src=JSON.parse(new TextDecoder().decode(raw)),{cfg,banks}=src,assets={};
  kitchenSource={cfg:{rig:structuredClone(cfg.rig),banks:cfg.banks},banks:{body:banks.body,face:banks.face,'bank_-1_0':banks['bank_-1_0']},kitchen:src.kitchen};
  for(const [k,parts]of Object.entries(cfg.banks))Object.assign(assets,await unbundle(banks[k],parts));
  if(!accepted)return;
  const viewer=viewCharacter(cfg,assets);
  try{portraits=StageArt.portraits(gl,entries.filter(e=>e.track),viewer,geometry,skeleton)}
  catch(error){console.warn('Using joint thumbnails',error)}
  viewer.set(data);actor=viewer;
  showRig=false;$('toast').hidden=true;then=0;fraction=0;menuArt();updateView()
 }catch(err){notify(err.message)}
 finally{busy=false;$('load').disabled=false;$('rigView').disabled=false}
}
$('import').onclick=()=>$('motionFile').click();
$('motionFile').onchange=async e=>{
 const f=e.target.files[0];e.target.value='';if(!f)return;
 try{
  if(f.size>32*1024*1024)throw Error(tr('Choose a JSON clip below 32 MB'));
  const v=JSON.parse(await f.text()),ok=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(x=>Number.isFinite(x)&&Math.abs(x)<1000);
  if(!Number.isFinite(v.duration)||v.duration<=0||v.duration>120||!Array.isArray(v.poses)||v.poses.length<2||v.poses.length>7500||!v.poses.every(r=>ok(r,207))||'grid' in v)throw Error(tr('Choose an exported motion JSON with 207 values per pose.'));
  for(const row of v.poses)for(let j=3;j<207;j+=4)if(Math.abs(Math.hypot(...row.slice(j,j+4))-1)>.01)throw Error(tr('Invalid joint rotation.'));
  for(const p of Object.values(v.props||{})){
   if(!Array.isArray(p.xyz_xyzw)||p.xyz_xyzw.length<2||!p.xyz_xyzw.every(x=>ok(x,7))||!Number.isFinite(p.parameter))throw Error(tr('Invalid prop trajectory.'))
  }
  let kitchen;
  if(v.kitchen?.version===1){
   const orig=entries.find(e=>e.id==='chop-wrist').track;
   if(v.poses.length!==orig.poses.length||Math.abs(v.duration-orig.duration)>.00001||v.props?.knife?.xyz_xyzw?.length!==v.poses.length)throw Error(tr('Use a complete wrist chopping JSON file.'));
   kitchen=orig.kitchen
  }
  const move=v.move?.version===1&&Number.isFinite(v.move.nowhere?.force)&&Array.isArray(v.floor)&&v.floor.length===v.poses.length&&v.floor.every(x=>ok(x,12));
  const shoves=move&&Array.isArray(v.shoves)&&v.shoves.every(s=>Number.isInteger(s.from)&&s.from>=0&&Array.isArray(s.rows)&&s.rows.length&&s.rows.every(x=>ok(x,6)))?v.shoves:undefined;
  const known=v.stride?.version===1||move;
  // A journey brings its orders along, so the body can be shoved here as well. Without them the file simply plays.
  const ways=move&&Array.isArray(v.move.chose)&&v.move.chose.every(c=>Number.isInteger(c?.order)&&Number.isFinite(c.at)&&typeof c.way==='string'&&Array.isArray(c.tried)&&c.tried.every(w=>typeof w?.[0]==='string'&&Number.isFinite(w[1])));
  let own={solver:'local'};
  if(ways)try{
   const {skill,settings,seed,label,orders}=v.move,recipe={label,...(seed===undefined?{}:{seed}),orders};
   if(skill)Steps.recipe(skill,{...settings,seed});else Steps.written(recipe);
   own={solver:'physics',...(skill?{skill,settings:{...settings,seed}}:{recipe})}
  }catch{}
  assign({id:'upload',angle:known?59:30,track:{duration:v.duration,poses:v.poses,props:v.props,kitchen,stride:v.stride?.version===1?v.stride:undefined,...(move?{move:ways?v.move:{...v.move,chose:undefined},floor:v.floor,shoves}:{}),controller:known?v.controller:undefined},title:f.name.slice(0,54),...own})
 }catch(err){notify(err.message)}
};
$('save').onclick=()=>{
 // A move that is still being solved is saved as soon as it is done.
 if(!data.live&&(asked||data.solving)){owed=true;notify(tr('Saving as soon as the move is solved…'),0)}else save()
};
function save(){
 owed=false;$('toast').hidden=true;
 const clip=data.live?pilot.clip():data;
 // Only neutral motion leaves the viewer. Bind matrices and character data stay local.
 const out={duration:clip.duration,poses:clip.poses,props:clip.props,kitchen:clip.kitchen,inputTicks:clip.inputTicks,stride:clip.stride,move:clip.move,floor:clip.floor,shoves:clip.shoves,controller:clip.controller||now.solver};
 const url=URL.createObjectURL(new Blob([JSON.stringify(out)],{type:'application/json'})),a=document.createElement('a');
 a.href=url;a.download=now.id+(now.turnTracks&&travel!=='straight'?'-'+travel:'')+(now.cards?'-'+rank:'')+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),30000)
}
$('play').onclick=()=>setPlaying(!playing);
$('seek').oninput=e=>{setPlaying(false);fraction=e.target.valueAsNumber/10000;draw()};
$('loop').onclick=()=>{loop=!loop;button($('loop'),loop)};
$('reset').onclick=()=>{angle=now.angle;pitch=usualPitch();zoom=usualZoom();if(data.live)pilot.begin();closeUp=false;$('detail').textContent=tr('Hands');draw()};
$('detail').onclick=()=>{closeUp=!closeUp;angle=closeUp?37:now.angle;pitch=closeUp?.53:.22;zoom=1;$('detail').textContent=closeUp?tr('Overview'):tr('Hands');draw()};
for(let b of all('[data-camera]'))b.onclick=()=>{angle=+b.dataset.camera;pitch=data.live?.36:.1;draw()};
for(let b of all('[data-count]'))b.onclick=()=>{rank=+b.dataset.count;assign(now,true)};
let drag;
canvas.onpointerdown=e=>{
 if(touches(e)){grasp={from:spot(e),to:spot(e),playing};if(!data.live)setPlaying(false)}else drag=[e.clientX,e.clientY,angle,pitch];
 canvas.setPointerCapture(e.pointerId)
};
canvas.onpointermove=e=>{
 if(grasp){grasp.to=spot(e);draw();return}
 if(!drag){
  const over=touches(e);canvas.style.cursor=over?'crosshair':'';
  if(over)prepare();
 }
 if(drag){angle=drag[2]-(e.clientX-drag[0])*.43;pitch=Math.max(-.72,Math.min(.94,drag[3]+(e.clientY-drag[1])*.006));draw()}
};
canvas.onlostpointercapture=()=>{
 drag=null;if(!grasp)return;
 const {playing:was}=grasp,hard=Math.hypot(...aimed())>=.1;
 if(hard)shove();else setPlaying(was);
 grasp=null;draw()
};
canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.55,Math.min(2.7,zoom*Math.exp(-e.deltaY*.001)));draw()},{passive:false});
function step(delta){
 setPlaying(false);const last=data.poses.length-1;
 fraction=Math.max(0,Math.min(last,Math.round(fraction*last)+delta))/last;draw()
}
$('previous').onclick=()=>step(-1);
$('next').onclick=()=>step(1);
const toggleFocus=()=>{
 const on=document.body.classList.toggle('focus');
 button($('focus'),on);$('focus').querySelector('use').setAttribute('href',on?'#shrink':'#expand')
};
$('focus').onclick=toggleFocus;
$('scenery').onclick=()=>{
 const on=$('scenery').getAttribute('aria-pressed')!=='true';
 button($('scenery'),on);storage.put('scenery',on?'on':'off');
 $('land').hidden=!on;resize()
};
$('filter').oninput=filterMenu;
matchMedia('(max-width:850px)').addEventListener('change',e=>{
 if(e.matches){$('filter').value='';filterMenu()}
});
document.addEventListener('keydown',e=>{
 if($('promptFallback').open||dialog.open||e.metaKey||e.ctrlKey||e.altKey)return;
 if(e.key==='Escape'&&document.body.classList.contains('focus'))toggleFocus();
 if(e.target.matches('input[type=search],select'))return;
 if(e.key==='/'&&$('filter').clientWidth){e.preventDefault();$('filter').focus();return}
 if(data?.live&&(pilot.keys[e.code]||e.key==='Shift')){if(!e.target.matches('input'))e.preventDefault();pilot.held.add(e.code);return}
 if(e.key===' '&&!e.target.matches('button')){e.preventDefault();setPlaying(!playing)}
 if([',','.'].includes(e.key)&&!data.live)step(e.key===','?-1:1)
});

document.addEventListener('keyup',e=>pilot?.held.delete(e.code));
addEventListener('blur',()=>pilot?.held.clear());

for(const [mode,text] of [['live','Live'],['poses','Key poses'],['gait','Locomotion'],['physics','Physics'],['clip','Motion tracks']]){
 if(!entries.some(e=>e.solver===mode))continue;
 const title=document.createElement('h3');title.dataset.text=text;title.dataset.group=mode;$('menu').append(title);
 for(const e of entries.filter(x=>x.solver===mode)){
  const b=document.createElement('button');
  b.innerHTML='<canvas aria-hidden="true"></canvas><span class="menuCopy"><span class="motionName"></span><span class="motionMeta"></span></span><span aria-hidden="true" class="playing"><i></i><i></i><i></i></span>';
  if(e.number)b.querySelector('.motionMeta').textContent=fmt(e.number)+'  ·  '+fixed(e.seconds)+' s';else b.querySelector('.motionMeta').dataset.text='In real time';
  b.dataset.motion=e.id;b.onclick=()=>assign(e);buttons.set(e.id,b);$('menu').append(b);
 }
}
localizeUI();menuArt();
button($('scenery'),storage.get('scenery')!=='off');
window.studioStatus=()=>({clip:now?.id,rank:now?.cards?rank:null,poses:data?.poses.length,character:!!actor&&!showRig,kitchen:!!chef,cuts:cutCount,draws,playing,progress:fraction,solving:!!lab?.busy,live:data?.live&&pilot.ready?{seconds:pilot.seconds,eye:[...pilot.eye],way:pilot.news?.way,force:pilot.news?.force,thought:pilot.news?.seconds,path:pilot.path.at(-1)}:undefined,nowhere:data?.move?.nowhere.force,ways:data?.move?.chose?.map(c=>c.way),error:gl?.getError()??0});
new ResizeObserver(resize).observe($('stage'));
new ResizeObserver(()=>{
 if(dialog.open&&fitCanvas($('banner'),Math.min(devicePixelRatio||1,2)))StageArt.landscape($('banner'),true)
}).observe($('banner'));
resize();
try{
 assign(entries.find(x=>x.id===location.hash.slice(1))||entries.find(x=>x.solver!=='live'));
 if(accepted&&AC02_FILE)selectCharacter();
 else if(!accepted&&storage.get('skeletonOnly')!==LIBRARY.agreementId)openLicense();
 requestAnimationFrame(frame)
}catch(err){notify(err.message,0);console.error(err)}
})();
