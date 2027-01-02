/* Ajian Motion. FK on the public A-pose skeleton only. */
(() => {
  const {rig}=window.AjianLibrary;
  if(location.protocol==='file:'){
    const cache=window.ajianCache=new Map();
    const getBytes=async (item,fmt)=>{
      const id=item.id;
      if(!window.AjianLibrary.clips.some(c=>c.id===id)||!/^[-_a-z0-9]+\/[-_a-z0-9]+$/i.test(id))throw Error('Invalid ID');
      if(!cache.has(id))await new Promise((ok,fail)=>{
        const script=document.createElement('script');
        script.onload=()=>{script.remove();ok()};
        script.onerror=()=>{script.remove();fail(Error('Run python gallery/catalogue.py --offline or use a local HTTP server'))};
        script.src='../local/gallery-cache/'+id+'.js';document.head.append(script);
      });
      const buf=Uint8Array.from(atob(cache.get(id)[fmt]),c=>c.charCodeAt(0));
      if(cache.size>6)cache.delete(cache.keys().next().value);
      return new Response(new Blob([buf]).stream().pipeThrough(new DecompressionStream('deflate')));
    };
    window.ajianLocal=async item=>(await getBytes(item,'json')).json();
    window.ajianDownload=async (item,fmt)=>{
      const raw=await (await getBytes(item,fmt)).blob();
      const link=document.createElement('a');
      link.href=URL.createObjectURL(raw);
      link.download=item[fmt].split('/').pop();
      document.body.append(link);link.click();link.remove();
      setTimeout(()=>URL.revokeObjectURL(link.href),60000);
    };
  }
  const along=(a,b,u=1)=>a.map((s,i)=>s+b[i]*u);
  const diff=(a,b)=>along(a,b,-1);
  const scale=(a,k)=>a.map(v=>v*k);
  const dot=(a,b)=>a.reduce((s,v,k)=>s+v*b[k],0);
  const unit=a=>scale(a,1/(Math.hypot(...a)||1));
  const cross=([a,b,c],[x,y,z])=>[b*z-c*y,c*x-a*z,a*y-b*x];
  const product=([a,b,c,d],[x,y,z,w])=>[d*x+a*w+b*z-c*y,d*y+b*w+c*x-a*z,d*z+c*w+a*y-b*x,d*w-a*x-b*y-c*z];
  const rotate=(q,v)=>{const k=scale(cross(q,v),2);return along(along(v,k,q[3]),cross(q,k))};
  const up=[0,1,0], fwd=[0,0,1], right=[1,0,0];
  const offsets=rig.rest.map((v,j)=>rig.parent[j]>=0?diff(v,rig.rest[rig.parent[j]]):v);
  function pose(clip,t) {
    const rows=clip.poses, k=Math.max(0,Math.min(1,t/clip.duration))*(rows.length-1);
    const a=rows[Math.floor(k)], b=rows[Math.ceil(k)], f=k%1;
    const p=[],q=[[0,0,0,1]];
    for(const [m,j] of rig.ids.entries()) {
      const l=3+4*m,h=rig.parent[j],a0=a.slice(l,l+4),b0=b.slice(l,l+4);
      const local=unit(along(scale(a0,1-f),b0,dot(a0,b0)<0?-f:f));
      q[j]=product(q[h],local);
      p[j]=j===1?a.slice(0,3).map((v,i)=>v+(b[i]-v)*f):along(p[h],rotate(q[h],offsets[j]));
    }
    return {p,q};
  }
  // Revolved surfaces. The longitudinal profile varies with the bone.
  function renderer(canvas) {
    const gl=canvas.getContext('webgl2',{antialias:true,alpha:true,premultipliedAlpha:true,preserveDrawingBuffer:true});
    if(!gl)return fallback(canvas);
    const props=typeof Geometry!=="undefined"?Geometry.webgl(gl):null;
    const vao=gl.createVertexArray();gl.bindVertexArray(vao);
    const program=gl.createProgram();
    const compile=(type,code)=>{
      const s=gl.createShader(type);gl.shaderSource(s,'#version 300 es\n'+code);gl.compileShader(s);
      if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));
      gl.attachShader(program,s);
    };
    compile(gl.VERTEX_SHADER,`precision highp float;
    in vec3 pos;uniform vec3 base;uniform mat3 axes,cam;uniform vec2 screen;
    uniform vec3 shape;out vec3 normal;out vec3 point;
    void main(){
      float u=pos.y;float hl=shape.y;
      float w=1.+shape.z*u;
      vec3 pt=vec3(pos.x*w*shape.x,u*hl,pos.z*w*shape.x);
      vec3 n=vec3(pos.x/shape.x,(u*w-shape.z*(1.-u*u))/hl,pos.z/shape.x);
      normal=normalize(axes*n);point=pos;
      vec3 projected=cam*(base+axes*pt);
      gl_Position=vec4(projected.xy*screen,-projected.z*.067,1.);
    }`);
    compile(gl.FRAGMENT_SHADER,`precision highp float;
    uniform vec4 color;uniform mat3 cam;in vec3 normal;in vec3 point;out vec4 result;
    void main(){
      vec3 n=normalize(normal);float z=max(0.,(cam*n).z);
      vec3 key=normalize(vec3(-.48,.79,.46));
      vec3 nc=cam*n;
      float diffuse=dot(nc,key)*.5+.5;
      vec3 c=color.rgb*(.55+.56*diffuse)+vec3(.02,.031,.031)*(1.-z);
      c+=.12*pow(max(0.,dot(nc,normalize(key+vec3(0,0,1)))),30.)+.10*pow(1.-z,3.);
      if(color.a<.99){float a=color.a*pow(max(0.,1.-dot(point.xz,point.xz)),2.);result=vec4(color.rgb*a,a);}
      else result=vec4(c,1.);
    }`);
    gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
    gl.useProgram(program);
    const uniform=k=>gl.getUniformLocation(program,k);
    const cam=uniform('cam'),screen=uniform('screen'),axes=uniform('axes'),base=uniform('base'),shape=uniform('shape'),color=uniform('color');
    const points=[],ix=[];
    const n=24,m=18;
    for(let j=0;j<=m;j++){
      const b=j*Math.PI/m;
      for(let i=0;i<=n;i++){
        const a=i*2*Math.PI/n,k=(n+1)*j+i;
        points.push(Math.sin(b)*Math.cos(a),Math.cos(b),Math.sin(b)*Math.sin(a));
        if(i<n&&j<m)ix.push(k,k+n+1,k+1,k+1,k+n+1,k+n+2);
      }
    }
    function send(key,arr) {gl.bindBuffer(key,gl.createBuffer());gl.bufferData(key,arr,gl.STATIC_DRAW)}
    send(gl.ARRAY_BUFFER,new Float32Array(points));send(gl.ELEMENT_ARRAY_BUFFER,new Uint16Array(ix));
    const pos=gl.getAttribLocation(program,'pos');gl.enableVertexAttribArray(pos);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,0,0);
    gl.enable(gl.DEPTH_TEST);gl.enable(gl.BLEND);gl.blendFunc(gl.ONE,gl.ONE_MINUS_SRC_ALPHA);
    return (pieces,view,sx,sy,center,scene,t)=>{
      gl.viewport(0,0,canvas.width,canvas.height);gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
      if(props&&scene)props({rightV:view[0],upV:view[1],V:view[2],center,scale:[sx,sy]},scene,t);
      gl.useProgram(program);gl.bindVertexArray(vao);
      gl.uniformMatrix3fv(cam,false,[0,1,2].flatMap(j=>view.map(r=>r[j])));
      gl.uniform2f(screen,sx,sy);
      for(const [p,x,y,z,r,l,ratio,paint]of pieces){
        gl.depthMask(paint[3]===1);
        gl.uniform3fv(base,p);gl.uniformMatrix3fv(axes,false,[...x,...y,...z]);
        gl.uniform3f(shape,r,l,ratio);gl.uniform4fv(color,paint);gl.drawElements(gl.TRIANGLES,ix.length,gl.UNSIGNED_SHORT,0);
      }
      gl.depthMask(true);
    };
  }
  function fallback(c) {
    const ctx=c.getContext('2d');
    return (pieces,view,sx,sy)=>{
      const [x,y,z]=view,s=sx*c.width*.5;
      ctx.clearRect(0,0,c.width,c.height);
      pieces.sort((a,b)=>dot(a[0],z)-dot(b[0],z));
      for(const [o,,v,,r,l,,color]of pieces){
        ctx.beginPath();ctx.fillStyle='rgba('+color.slice(0,3).map(a=>Math.round(a*255)).join(',')+','+color[3]+')';
        const k=dot(v,z),w=Math.sqrt(Math.max(0,1-k*k)*l*l+r*r*k*k);
        ctx.ellipse(c.width/2+s*dot(x,o),c.height/2-s*dot(y,o),s*w,s*r,Math.atan2(-dot(y,v),dot(x,v)),0,7);ctx.fill();
      }
    };
  }
  // The landmarks use the exact same local pose and clock as the character.
  function skeleton(p,q,center,showBones){
    const v=[];
    const floor=Math.min(p[71][1],p[85][1])-.077;
    const shade=(o,r,d,a)=>v.push([diff(o,center),right,up,scale(fwd,d/r),r,.002,0,[.05,.17,.17,a]]);
    shade([p[1][0],floor,p[1][2]],.51,.34,.14);
    for(const s of [71,85])shade([p[s][0],floor,p[s][2]],.16,.19,.19);
    if(!showBones)return v;
    const jade=[.03,.43,.40,1],navy=[.09,.22,.255,1],gold=[1,.55,.205,1];
    const joint=(point,r,paint)=>v.push([diff(point,center),right,up,fwd,r,r,0,paint]);
    for(const j of rig.ids){
      const h=rig.parent[j],digit=(j>9&&j<25)||(j>35&&j<51);
      const r=digit?.005:j===1?.029:.018;
      if(h){
        const axis=unit(diff(p[j],p[h])),perp=unit(cross(axis,Math.abs(axis[1])<.91?up:right));
        const mid=scale(along(p[j],p[h]),.5),thick=r*.69;
        v.push([diff(mid,center),perp,axis,cross(perp,axis),thick,
          Math.hypot(...diff(p[j],p[h]))*.5+r*.5,-.15,navy]);
      }
      joint(p[j],r,[1,9,35,71,85].includes(j)?gold:jade);
    }
    joint(along(p[5],rotate(q[5],[0,.048,0])),.063,jade);
    joint(along(p[5],rotate(q[5],[0,.047,.065])),.014,gold);
    return v;
  }
  class AjianPlayer {
    constructor(canvas){
      this.canvas=canvas;this.draw=renderer(canvas);this.angle=1.09;this.elev=.17;this.time=0;this.scene=true;this.auto=true;
      this.mode='ajian';this.actor=null;
      const gl=canvas.getContext('webgl2');
      this.ready=window.AjianPreview.create(gl).then(actor=>{
        if(actor && this.clip)actor.set(this.clip);
        this.actor=actor;
        if(!actor)this.mode='skeleton';
      }).catch(e=>{
        this.mode='skeleton';this.previewError=e;
        console.warn('Character preview unavailable',e.message);
      }).then(()=>{
        this.modelDone=true;
        if(this.clip)this.render(this.time);
        canvas.dispatchEvent(new Event('characterready'));
      });
      // On a slow connection make the timeline usable while the model downloads.
      this.startup=Promise.race([this.ready,new Promise(resolve=>setTimeout(resolve,1400))]);
      let drag=null;
      canvas.style.touchAction='pan-y';
      canvas.addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY,this.angle,this.elev];canvas.setPointerCapture(e.pointerId)});
      canvas.addEventListener('lostpointercapture',()=>drag=null);
      canvas.addEventListener('pointermove',e=>{
        if(!drag)return;
        this.auto=false;this.angle=drag[2]-(e.clientX-drag[0])*.011;
        this.elev=Math.min(.99,Math.max(-.36,drag[3]+(e.clientY-drag[1])*.008));
        this.render(this.time);
      });
      new ResizeObserver(()=>this.render(this.time)).observe(canvas);
    }
    setMode(mode) {
      this.mode=mode==='ajian'&&this.actor?'ajian':'skeleton';
      this.render(this.time);
    }
    setScene(show){this.scene=show;this.render(this.time)}
    setView(key='angle'){
      this.auto=key==='angle';
      this.angle=({side:Math.PI/2,front:0,back:Math.PI,angle:this.preferred??1.09})[key]??1.09;
      this.elev=this.auto?(this.defaultElev??.17):.17;this.render(this.time)
    }
    async load(item) {
      this.abort?.abort();const ctl=this.abort=new AbortController();
      let clip;
      if(location.protocol==='file:'&&window.ajianLocal)clip=await window.ajianLocal(item);
      else {
        const r=await fetch(item.json,{signal:ctl.signal});
        if(!r.ok)throw Error('HTTP '+r.status);
        clip=await r.json();
      }
      if(ctl.signal.aborted)throw new DOMException('Changed clip','AbortError');
      if(!clip.duration||clip.poses?.length!==item.frames||!clip.poses.every(x=>x.length===207))throw Error('Invalid motion');
      // Vertical camera follows stairs and climbs, but lets each running stride breathe.
      const windowSize=Math.round(.24*clip.poses.length/clip.duration);
      this.heights=clip.poses.map((row,i)=>{
        let sum=0,w=0;
        for(let j=-windowSize;j<=windowSize;j++){
          const q=clip.poses[i+j];if(!q)continue;
          const wt=windowSize+1-Math.abs(j);
          sum+=wt*q[1];w+=wt;
        }
        return sum/w;
      });
      this.aquatic=item.group==='aquatic';
      this.extraWidth=/^(ride|timber|frame|work)\//.test(item.id);
      this.globe=item.id==='juggle/Globe';
      const subject=item.id.split('/')[1];
      this.neighborhood=['daily','home','town','shop','garden','craft','stage'].includes(item.group);
      const profiles={PaintSky:[2.34,.29],FlyKite:[1.27,.15],PostLetter:[1.34,.24],ClearMirror:[2.53,.29],HangShirt:[2.36,.28],BakeTray:[2.30,.42],VacuumSeat:[2.01,.39],SwapCell:[2.18,.78],RinsePlate:[-1.22,.5],InspectLeaf:[.95,.35],BindNotebook:[1.78,.58],ShopWindow:[2.35,.19],HedgeShears:[1.42,.21],AppleReach:[1.51,.31],HiveFrame:[.84,.31],Curtains:[2.63,.22],SewingHoop:[2.39,.53],WindChime:[-.41,.20],WrapGift:[1.01,.58],PourOver:[.51,.48],AbacusSale:[1.92,.60],WeighFruit:[.88,.46],DinnerReveal:[.95,.26],ShakeDrink:[.52,.20],CrepeFlip:[-.62,.30],Headset:[.67,.21],SpinTop:[1.04,.52],BuildArch:[-.92,.44],KnightMove:[1.2,.58],CanalWatch:[1.79,.51],BenchWait:[.56,.14],ShareUmbrella:[-.47,.17],FeedPigeons:[1.23,.37],BlowBubbles:[1.11,.24],ThankfulBow:[.62,.13],CatchTheWind:[-.41,.24],PaperGlider:[1.17,.19],TurnPage:[1.92,.42],ShelfSearch:[2.27,.31],CradleBooks:[.68,.28],Broadsheet:[.49,.21],StudyScroll:[1.05,.27],DozeOff:[1.13,.26],Autograph:[2.15,.6],BoardGraph:[2.53,.23],InkSeal:[1.19,.45],PinNotice:[2.53,.30],SortTabs:[1.58,.41],Keyboard:[2.18,.51],DragMouse:[2.3,.44],Laptop:[1.93,.39],DeskCall:[-.93,.31],CopyPage:[1.63,.37],PullScreen:[2.27,.31],SelfPortrait:[-.83,.20],LowShot:[.7,.28],TripodPan:[-.88,.26],InstantPrint:[.60,.36],ShoulderCam:[.92,.18],PotThrow:[1.0,.36],Keys:[2.17,.4],Shuttle:[1.95,.36],Accordion:[.49,.20],Strum:[.29,.13],Puppet:[.33,.2],LetterPress:[1.17,.45],SpinDrop:[.39,.17]};
      this.landscape=['FlyKite','ShareUmbrella','WindChime','PullScreen','Curtains','FeedPigeons','AppleReach','FitBulb','HangShirt','RollShade','PaperGlider','ThrowBouquet','Baton','Banner','Diabolo','TopHat','Arabesque','Cymbals','Gong'].includes(subject);
      this.cardHeight=subject==='FlyKite'?1.26:this.landscape ? .99:.825;
      this.kite=subject==='FlyKite';
      this.defaultElev=this.neighborhood?(profiles[subject]?.[1]??.215):.17;
      this.preferred=this.neighborhood?(profiles[subject]?.[0]??.84):this.aquatic?1.32:item.id==='work/Mix136Q07MainC'?2.41:item.id.startsWith('climb/')?1.94:1.09;
      if(this.auto){this.angle=this.preferred;this.elev=this.defaultElev;}
      await this.startup;
      if(ctl.signal.aborted)throw new DOMException('Changed clip','AbortError');
      this.actor?.set(clip);
      this.clip=clip;this.render(0);
    }
    render(seconds){
      if(!this.clip)return;
      this.time=seconds;
      const canvas=this.canvas,dpr=Math.min(2,devicePixelRatio||1);
      const w=Math.max(1,Math.round(canvas.clientWidth*dpr)),h=Math.max(1,Math.round(canvas.clientHeight*dpr));
      if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
      const {p,q}=pose(this.clip,seconds);
      const a=this.angle,e=this.elev,z=[Math.sin(a)*Math.cos(e),Math.sin(e),Math.cos(a)*Math.cos(e)],x=unit(cross(z,up)),y=cross(x,z);
      const u=Math.max(0,Math.min(1,seconds/this.clip.duration)),k=u*(this.heights.length-1);
      const base=this.heights[Math.floor(k)]*(1-k%1)+this.heights[Math.ceil(k)]*(k%1);
      const highest=Math.max(...rig.ids.map(j=>p[j][1]+(j===5?.18:.046)));
      const lowest=Math.min(...rig.ids.map(j=>p[j][1]-.046));
      const current=Math.min(lowest+.97,Math.max(highest-.95,base-.077));
      const focus=[p[1][0],(this.neighborhood ? this.cardHeight : current)-(this.globe ? .24 : 0),p[1][2]+(this.neighborhood ? .085:0)];
      const scale=Math.min(h/(this.kite?3.26:this.globe?2.89:this.landscape?2.43:2.08),w/(this.aquatic?2.59:this.extraWidth?2.78:1.94));
      const sx=2*scale/w, sy=2*scale/h;
      const show=this.mode==='ajian'&&this.actor;
      this.draw(skeleton(p,q,focus,!show),[x,y,z],sx,sy,focus,this.scene?this.clip.props:null,u);
      if(show) this.actor.draw({rightV:x,upV:y,V:z,center:focus,scale:[sx,sy]},seconds);
      canvas.dataset.model=show?'ajian':'skeleton';
    }
  }
  window.AjianPlayer=AjianPlayer;
})();
