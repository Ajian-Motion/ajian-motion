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
const preferred=new URLSearchParams(location.search).get('lang')||navigator.language||'en';
let lang=['ja','zh'].includes(preferred.slice(0,2))?preferred.slice(0,2):'en';
const tr=key=>LIBRARY.locales[lang]?.[key]??key;
const labels=new Map();
function localizeUI(){
 document.documentElement.lang=localeNames[lang];
 document.title='Ajian Motion · '+tr('Selected motions');
 $('language').value=lang;$('uiLanguage').value=lang;
 for(const el of all('#libTitle,#import,#save,#start,#loop,[data-camera],#reset,dialog h2,#agreement,#cancel,#menu h3')){
  if(!labels.has(el))labels.set(el,el.textContent);
  el.textContent=tr(labels.get(el));
 }
 for(const el of all('#menu,#speed,#seek,.modes')){
  if(!labels.has(el))labels.set(el,el.getAttribute('aria-label'));
  el.setAttribute('aria-label',tr(labels.get(el)));
 }
 for(const b of all('[data-motion]')){
  const e=entries.find(e=>e.id===b.dataset.motion);
  b.lastChild.nodeValue=tr(e.title)
 }
 $('counter').textContent=entries.length+tr(' clips');
 $('load').textContent=tr(actor?'Unload Ajian':'Load Ajian');
 $('play').setAttribute('aria-label',tr(playing?'Pause':'Play'));
 if(actor)$('character').textContent=tr('Ajian   /   Non-commercial');
 if(now)refreshLabels(now);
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
if(!gl){notify(tr('Enable WebGL 2 in a current desktop browser, then reopen this file.'),0);return}
const geometry=Geometry.webgl(gl);
const button=(el,value)=>el.setAttribute('aria-pressed',value?'true':'false');
const fixed=(t)=>t.toFixed(2);
function setPlaying(b){
 if(b&&fraction>=1)fraction=0;
 playing=b;then=0;
 $('play').innerHTML='<svg viewBox="0 0 16 16"><path d="'+(b?'M3 1h4v14H3zM10 1h4v14h-4z':'M3 1L15 8 3 15Z')+'"/></svg>';
 $('play').setAttribute('aria-label',tr(b?'Pause':'Play'))
}
function reconstruct(entry){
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
function assign(entry,keep=false){
 data=reconstruct(entry);now=entry;
 closeUp=false;cutCount=0;
 const chop=!!data.kitchen;
 kitchenCanvas.hidden=!chop;$('detail').hidden=!chop;
 $('detail').textContent=tr('Hands');
 if(chop&&actor)prepareCuts();
 if(!chop&&!cooking)$('toast').hidden=true;
 if(!keep){angle=entry.angle??32;pitch=.11;zoom=1;fraction=0;setPlaying(true)}
 if(chop)pitch=.22;
 if(actor)actor.set(data);
 refreshLabels(entry);
 const isCard=!!entry.cards;
 document.querySelector('.modes').hidden=!isCard;
 for(let b of all('[data-count]'))button(b,+b.dataset.count===rank);
 for(let b of all('[data-motion]'))button(b,b.dataset.motion===entry.id);
 then=0;draw()
}
function refreshLabels(entry){
 const chop=!!data.kitchen;
 $('detail').textContent=closeUp?tr('Overview'):tr('Hands');
 $('title').textContent=entry.solver==='local'?entry.title:tr(entry.title);
 const isCard=!!entry.cards;
 $('subtitle').textContent=tr(({poses:'6.3 reconstruction',gait:'Gait controller preview',clip:'Motion template',local:'Local JSON'})[entry.solver])+'   /   '+fixed(data.duration)+' s   /   '+data.poses.length+tr(' frames');
 $('caption').textContent=isCard?tr('Key poses')+'   ·   '+rank:entry.solver==='gait'?tr('Procedural gait'):entry.solver==='clip'?tr('Editable motion track'):tr('Imported motion');
 $('note').textContent=isCard?tr('Change how many poses guide the reconstruction. Duration stays fixed.'):entry.solver==='gait'?tr('Generated by the Python controller. Change the recipe in the CLI.'):entry.solver==='clip'?tr('This example plays a complete trajectory, including any prop paths.'):tr('Showing the full sequence from your local file.');
 if(chop){
  $('note').textContent=tr('Select Hands for a close view. Press space to pause, then use comma or period to step through the cut.');
 }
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
 if(!data||!actor)return;
 const W=canvas.width,H=canvas.height;
 if(!W||!H)return;
 if(data.kitchen){
  ctx.clearRect(0,0,W,H);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  if(!chef){prepareCuts();return}
  cutCount=chef(data,actor.native(),fraction,angle,pitch,zoom,closeUp);
  $('caption').textContent=tr('Wrist-led cuts')+'   ·   '+cutCount+' / 7';
 }else{
 const row=sample(data.poses,fraction),a=angle*Math.PI/180;
 const V=[Math.sin(a)*Math.cos(pitch),Math.sin(pitch),Math.cos(a)*Math.cos(pitch)],rightV=[-Math.cos(a),0,Math.sin(a)],upV=cross(rightV,V);
 const stretch=now.id==='02-stretch',ratio=H/Math.max(1,canvas.getBoundingClientRect().height);
 const space=Math.min(70*ratio,.21*H);
 const pix=Math.min(W/1.81,(H-space)/(stretch?2.29:1.98))*zoom;
 const center=add([row[0]*.76,stretch?1.02:.845,row[2]],upV,-space*.44/pix);
 const view={V,rightV,upV,center,scale:[2*pix/W,2*pix/H]};
 const point=p=>{const u=sub(p,center);return [W/2+pix*dot(u,rightV),H/2-pix*dot(u,upV)]};
 gl.viewport(0,0,W,H);gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
 const scene=actor.paint(view,fraction*data.duration);
 ctx.clearRect(0,0,W,H);
 const shadow=(v,w,h,alpha)=>{
  const [x,y]=point(v);ctx.save();ctx.translate(x,y);ctx.scale(w*pix,h*pix);
  const grad=ctx.createRadialGradient(0,0,0,0,0,1);grad.addColorStop(0,'rgba(39,62,47,'+alpha+')');grad.addColorStop(1,'rgba(39,62,47,0)');
  ctx.fillStyle=grad;ctx.fillRect(-1,-1,2,2);ctx.restore()
 };
 shadow([row[0],0,row[2]],.67,.098,.19);
 for(const j of [71,85]){
  const f=scene.bone(j);shadow([f[0],0,f[2]],.21,.039,.27*Math.max(0,1-(f[1]-.078)*6));
 }
 const y=point([row[0],0,row[2]])[1];
 ctx.save();ctx.strokeStyle='#81938322';ctx.lineWidth=1;
 for(let i=-8;i<9;i++){
  ctx.beginPath();ctx.moveTo(W/2+i*pix*.53,y-.19*pix);ctx.lineTo(W/2+i*pix*1.05,H);ctx.stroke();
  ctx.beginPath();ctx.moveTo(0,y+(i-1)*pix*.064);ctx.lineTo(W,y+(i-1)*pix*.064);if(i>=-1)ctx.stroke()
 }
 ctx.restore();
 geometry(view,data.props,fraction);
 }
 $('seek').value=Math.round(fraction*10000);
 $('clock').textContent=fixed(fraction*data.duration)+' / '+fixed(data.duration)+' s';
 for(const b of all('[data-camera]'))button(b,Math.abs((angle-Number(b.dataset.camera))%360)<.5);
 draws++
}
function resize(){
 const rect=$('stage').getBoundingClientRect(),s=Math.min(devicePixelRatio||1,2);
 for(const c of [canvas,floor,kitchenCanvas]){c.width=Math.round(rect.width*s);c.height=Math.round(rect.height*s)}
 draw()
}
function frame(t){
 if(playing&&actor&&data&&(!data.kitchen||chef)&&!document.hidden&&!$('license').open){
  const dt=then?Math.min(.12,(t-then)*.001):0;
  fraction+=dt*Number($('speed').value)/data.duration;
  if(fraction>=1){if(loop)fraction%=1;else{fraction=1;setPlaying(false)}}
  draw()
 }
 then=t;requestAnimationFrame(frame)
}

function showTerms(){
 $('browse').textContent=AC02_FILE?tr('Start with Ajian'):tr('Choose .ajian file');
 $('hint').textContent=AC02_FILE?tr('Ajian AC02 is included in this kit. Use locally for non-commercial tests and share rendered videos only.'):tr('Select Ajian-AC02.ajian from Ajian-Character in the full kit. Non-commercial use only.');

 $('terms').textContent=terms[lang].replace(/^#+ /gm,'').replaceAll('**','');$('terms').scrollTop=0;
 
}
const dialog=$('license');
$('load').onclick=()=>{
 if(actor){ const url=new URL(location.href);url.searchParams.set('lang',lang);if(url.href===location.href)location.reload();else location.replace(url.href);return }
 $('consent').checked=false;$('browse').disabled=true;$('feedback').textContent='';
 showTerms();dialog.showModal()
};
$('language').onchange=$('uiLanguage').onchange=e=>{
 lang=e.target.value;localizeUI();
 if(dialog.open)showTerms();
};
$('cancel').onclick=()=>dialog.close();
$('consent').onchange=()=>{$('browse').disabled=busy||!$('consent').checked};
$('browse').onclick=()=>{
 if(!dialog.open||!$('consent').checked||busy)return;
 if(AC02_FILE)loadCharacter(new File([bytes(AC02_FILE)],asset.name));
 else $('actorFile').click()
};
$('actorFile').onchange=e=>{const f=e.target.files[0];e.target.value='';loadCharacter(f)};
async function loadCharacter(f){
 if(!f||busy||!dialog.open||!$('consent').checked)return;
 busy=true;$('browse').disabled=true;
 try{
  $('feedback').textContent=tr('Checking the local file…');
  if(f.size!==asset.size)throw Error(tr('Select the Ajian-AC02.ajian file from this release.'));
  if(!crypto.subtle)throw Error(tr('This browser cannot verify the file. Use a recent Chrome or Edge.'));
  const raw=await f.arrayBuffer();
  const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',raw)),x=>x.toString(16).padStart(2,'0')).join('');
  if(hash!==asset.sha256)throw Error(tr('The file does not match this release.'));
  const src=JSON.parse(new TextDecoder().decode(raw)),{cfg,banks}=src,assets={};
  kitchenSource={cfg:{rig:structuredClone(cfg.rig),banks:cfg.banks},banks:{body:banks.body,face:banks.face,'bank_-1_0':banks['bank_-1_0']},kitchen:src.kitchen};
  for(const [k,parts]of Object.entries(cfg.banks))Object.assign(assets,await unbundle(banks[k],parts));
  if(!dialog.open||!$('consent').checked)return;
  const viewer=viewCharacter(cfg,assets);viewer.set(data);actor=viewer;
  $('start').hidden=true;$('character').textContent='Ajian   /   Non-commercial';$('load').textContent=tr('Unload Ajian');
  dialog.close();then=0;draw()
 }catch(err){$('feedback').textContent=err.message}
 finally{busy=false;$('browse').disabled=!$('consent').checked}
};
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
  assign({id:'upload',angle:30,track:{duration:v.duration,poses:v.poses,props:v.props,kitchen},title:f.name.slice(0,54),solver:'local'})
 }catch(err){notify(err.message)}
};
$('save').onclick=()=>{
 // Only neutral motion leaves the viewer. Bind matrices and character data stay local.
 const out={duration:data.duration,poses:data.poses,props:data.props,kitchen:data.kitchen,inputTicks:data.inputTicks,controller:data.controller||now.solver};
 const url=URL.createObjectURL(new Blob([JSON.stringify(out)],{type:'application/json'})),a=document.createElement('a');
 a.href=url;a.download=now.id+(now.cards?'-'+rank:'')+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),30000)
};
$('play').onclick=()=>setPlaying(!playing);
$('seek').oninput=e=>{setPlaying(false);fraction=e.target.valueAsNumber/10000;draw()};
$('loop').onclick=()=>{loop=!loop;button($('loop'),loop)};
$('reset').onclick=()=>{angle=now.angle;pitch=data.kitchen?.22:.11;zoom=1;closeUp=false;$('detail').textContent=tr('Hands');draw()};
$('detail').onclick=()=>{closeUp=!closeUp;angle=closeUp?37:now.angle;pitch=closeUp?.53:.22;zoom=1;$('detail').textContent=closeUp?tr('Overview'):tr('Hands');draw()};
for(let b of all('[data-camera]'))b.onclick=()=>{angle=+b.dataset.camera;pitch=.1;draw()};
for(let b of all('[data-count]'))b.onclick=()=>{rank=+b.dataset.count;assign(now,true)};
let drag;
canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY,angle,pitch];canvas.setPointerCapture(e.pointerId)};
canvas.onpointermove=e=>{if(drag){angle=drag[2]-(e.clientX-drag[0])*.43;pitch=Math.max(-.72,Math.min(.94,drag[3]+(e.clientY-drag[1])*.006));draw()}};
canvas.onlostpointercapture=()=>drag=null;
canvas.addEventListener('wheel',e=>{e.preventDefault();zoom=Math.max(.55,Math.min(2.7,zoom*Math.exp(-e.deltaY*.001)));draw()},{passive:false});
document.addEventListener('keydown',e=>{
 if(dialog.open||e.target.matches('select,input,button')||e.metaKey||e.ctrlKey||e.altKey)return;
 if(e.key===' '){e.preventDefault();setPlaying(!playing)}
 if([',','.'].includes(e.key)){setPlaying(false);fraction=Math.max(0,Math.min(1,fraction+(e.key===','?-1:1)/(data.poses.length-1)));draw()}
});

for(const [mode,text] of [['poses','Key poses'],['gait','Locomotion'],['clip','Motion tracks']]){
  if(!entries.some(e=>e.solver===mode))continue;
 const title=document.createElement('h3');title.textContent=text;$('menu').append(title);
 for(const e of entries.filter(x=>x.solver===mode)){
  const b=document.createElement('button'),i=document.createElement('i');i.textContent=String(e.number).padStart(2,'0');
  b.append(i,e.title);b.dataset.motion=e.id;b.onclick=()=>assign(e);$('menu').append(b)
 }
}
localizeUI();
window.studioStatus=()=>({clip:now?.id,rank:now?.cards?rank:null,poses:data?.poses.length,character:!!actor,kitchen:!!chef,cuts:cutCount,draws,playing,progress:fraction,error:gl.getError()});
new ResizeObserver(resize).observe($('stage'));resize();
$('start').onclick=()=>$('load').click();
$('load').click();
try{assign(entries.find(x=>x.id===location.hash.slice(1))||entries[0]);requestAnimationFrame(frame)}
catch(err){notify(err.message,0);console.error(err)}
})();
