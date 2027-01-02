(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const {clips} = window.AjianLibrary;
  const localFile = location.protocol === 'file:';
  const selection = new URLSearchParams(location.search).get('set');
  const latest = selection === 'new';
  const residents = new Set(['daily','town','shop','home','garden','craft','stage']);
  const belongs = (key,c) => key === 'all' || (key === 'new' ? c.added : key === 'npc' ? residents.has(c.group) : key === c.group);
  const initial = clips.find(c => c.id === (latest ? 'basketball/LeftCorner' : 'daily/TurnPage')) || clips[0];
  const groups = ['all', 'new', 'npc', 'daily', 'town', 'home', 'shop', 'garden', 'craft', 'stage', 'move', 'terrain', 'parkour', 'balance', 'interaction', 'tools', 'sports', 'aquatic'];
  const translations = {
    en: {
      scope:"Ajian may be viewed and rotated here without a separate confirmation. The character license below applies to use of the character outside this gallery preview. The motion files stay under MIT.",
      library:'Motion library', license:'Motion license', ajian:'Ajian', skeleton:'Skeleton',
      notice:'Ajian is for preview only. Motion downloads exclude the character.', terms:'Character terms',
      loadingModel:'Loading Ajian…', noModel:'Ajian is unavailable. Showing the skeleton.', search:'Search motions', category:'Category',
      groups:['All', 'New', 'NPC life', 'Everyday', 'Neighbors', 'Home', 'Shops', 'Garden', 'Workshop', 'Stage', 'Movement', 'Terrain', 'Parkour', 'Balance', 'Interaction', 'Tools', 'Sports', 'Swimming'],
      empty:'No motions match your search.', clear:'Clear filters', loading:'Loading motion…',
      failed:'Could not load this preview.', retry:'Retry', angle:'3/4 view', front:'Front', back:'Back', side:'Side',
      free:'Custom', drag:'Drag to rotate', view:'Camera angle', expand:'Expand preview', close:'Close',
      play:'Play', pause:'Pause', seek:'Timeline', speed:'Playback speed', previous:'Previous motion', next:'Next motion',
      share:'Copy link', copied:'Link copied', shareId:'Copy motion ID', copiedId:'Motion ID copied',
      frames:'frames', joints:'51 joints', unit:'s',
      hideScene:'Hide props and scenery', showScene:'Show props and scenery',
      bvh:'Download BVH', json:'Download JSON', body:'Skeleton only · cm', props:'Includes props when available'
    },
    zh: {
      scope:"本页可直接观看、旋转预览阿笺，无需另行确认。预览以外的人物使用遵照下方人物协议。动作文件沿用 MIT 许可。",
      library:'动作库', license:'动作许可', ajian:'阿笺', skeleton:'骨架',
      notice:'阿笺仅供预览，动作下载不含人物模型。', terms:'人物使用协议', loadingModel:'正在加载阿笺…', noModel:'暂时无法加载阿笺，已切换到骨架。', search:'搜索动作', category:'分类',
      groups:['全部', '本次新增', 'NPC 日常', '文娱办公', '街坊', '居家', '店铺', '田园', '工坊', '演出', '移动', '地形', '跑酷', '平衡', '交互', '工具', '运动', '游泳'],
      empty:'没有找到匹配的动作。', clear:'清除筛选', loading:'正在加载动作…',
      failed:'无法加载此动作预览。', retry:'重试', angle:'斜前方', front:'正面', back:'背面', side:'侧面',
      free:'自定义', drag:'拖动旋转视角', view:'观察角度', expand:'放大预览', close:'关闭',
      play:'播放', pause:'暂停', seek:'时间轴', speed:'播放速度', previous:'上一条动作', next:'下一条动作',
      share:'复制链接', copied:'已复制链接', shareId:'复制动作 ID', copiedId:'已复制动作 ID',
      frames:'帧', joints:'51 个关节', unit:'秒',
      hideScene:'隐藏道具和环境', showScene:'显示道具和环境',
      bvh:'下载 BVH', json:'下载 JSON', body:'仅含骨骼 · 厘米', props:'保留已有的道具轨迹'
    },
    ja: {
      scope:"このページでは個別の同意操作なしで阿笺のプレビューを再生・回転できます。プレビュー以外のキャラクターの利用には下記の規約が適用されます。モーションは MIT ライセンスです。",
      library:'モーション一覧', license:'モーション利用条件', ajian:'阿笺', skeleton:'骨格',
      notice:'阿笺はプレビュー専用です。ダウンロードにキャラクターは含まれません。', terms:'キャラクター利用規約', loadingModel:'阿笺を読み込み中…', noModel:'阿笺を読み込めないため、骨格を表示しています。', search:'モーションを検索', category:'カテゴリー',
      groups:['すべて', '新着', 'NPCの日常', '日常', '街角', '自宅', 'お店', '畑', '工房', '舞台', '移動', '地形', 'パルクール', 'バランス', '操作', '道具', 'スポーツ', '水泳'],
      empty:'一致するモーションがありません。', clear:'絞り込みを解除', loading:'読み込み中…',
      failed:'プレビューを読み込めません。', retry:'再試行', angle:'斜め前', front:'正面', back:'背面', side:'側面',
      free:'カスタム', drag:'ドラッグで回転', view:'カメラの角度', expand:'プレビューを拡大', close:'閉じる',
      play:'再生', pause:'一時停止', seek:'タイムライン', speed:'再生速度', previous:'前のモーション', next:'次のモーション',
      share:'リンクをコピー', copied:'リンクをコピーしました', shareId:'モーション ID をコピー', copiedId:'モーション ID をコピーしました',
      frames:'フレーム', joints:'51 関節', unit:'秒',
      hideScene:'小道具と背景を隠す', showScene:'小道具と背景を表示',
      bvh:'BVH を保存', json:'JSON を保存', body:'骨格のみ · cm', props:'小道具の軌道があれば保持'
    }
  };
  let language = 'en';
  try {
    const saved = localStorage.getItem('ajian.gallery.language');
    if (Object.hasOwn(translations, saved)) language = saved;
  } catch {}
  let t = translations[language];
  let current, matches = clips, category = groups.includes(selection) && belongs(selection,fromHash()) ? selection : 'all', player;
  let state = 'loading', playing = false, scrubbing = false, time = 0, last = 0, raf = 0, request = 0;
  const groupName = key => t.groups[groups.indexOf(key)];
  const normalize = value => value.normalize('NFKC').toLowerCase();
  const index = new Map(clips.map(c => [c, normalize([c.en, c.zh, c.ja, c.id, c.featured || '', residents.has(c.group) ? 'npc 日常 life 暮らし' : ''].join(' '))]));
  const seconds = s => s.toFixed(2) + ' ' + t.unit;
  const label = (id, value) => {
    $(id).title = value;
    $(id).setAttribute('aria-label', value);
  };
  const symbol = (id, shape) => $(id).querySelector('use').setAttribute('href', '#' + shape);
  const hash = clip => '#' + clip.id;
  function fromHash() {
    let id;
    try { id = decodeURIComponent(location.hash.slice(1)); } catch {}
    if (id && Object.prototype.hasOwnProperty.call(window.AjianLibrary.redirects,id)) {
      id = window.AjianLibrary.redirects[id];
    }
    return clips.find(c => c.id === id) || initial;
  }

  function poseTile(el,clip) {
    const i=clips.indexOf(clip), slot=i%200, sheet=1+Math.floor(i/200);
    el.style.backgroundImage='';
    if (sheet>1) el.style.backgroundImage='url(poses'+sheet+'.webp)';
    el.style.setProperty('--px', (slot%10)/9*100+'%');
    el.style.setProperty('--py', Math.floor(slot/10)/19*100+'%');
  }
  const rows = new Map();
  for (const clip of clips) {
    const row = document.createElement('a');
    row.className = 'clip ' + (clip.group==='stage'?'onstage':clip.group);
    row.href = hash(clip);
    row.innerHTML = '<span class="badge" aria-hidden="true"><span class="pose"></span></span>'+
      '<span class="clipWords"><span class="clipName"></span><span class="clipType"></span></span>'+
      '<span class="playing" aria-hidden="true"><i></i><i></i><i></i></span><span class="length"></span>';
    poseTile(row.querySelector('.pose'),clip);
    row.addEventListener('click', event => {
      if (event.ctrlKey || event.metaKey || event.altKey || event.shiftKey) return;
      event.preventDefault();
      go(clip);
    });
    rows.set(clip, row);
    $('list').append(row);
  }
  const filters = groups.map(key => {
    const btn = document.createElement('button');
    btn.hidden = key !== 'all' && !clips.some(c => belongs(key,c));
    btn.onclick = () => { category = key; filter(true); if(matches.length && !matches.includes(current)) go(matches[0]); };
    $('filters').append(btn);
    return btn;
  });
  function filter(reset) {
    const terms = normalize($('search').value.trim()).split(/\s+/);
    matches = clips.filter(c => belongs(category,c) && terms.every(word => index.get(c).includes(word)));
    const visible = new Set(matches);
    for (const [clip, row] of rows) row.hidden = !visible.has(clip);
    filters.forEach((btn, i) => btn.setAttribute('aria-pressed', category === groups[i]));
    $('count').textContent = matches.length.toLocaleString('en-US');
    $('list').hidden = !matches.length;
    $('empty').hidden = Boolean(matches.length);
    if (reset) $('list').scrollTop = 0;
    updateSkip();
  }
  function updateSkip() {
    $('previous').disabled = $('next').disabled = !matches.length || (matches.length === 1 && matches[0] === current);
  }
  function reveal() {
    const row = rows.get(current);
    if (!row || row.hidden) return;
    const list = $('list'), a = row.getBoundingClientRect(), b = list.getBoundingClientRect();
    if (a.top < b.top || a.bottom > b.bottom) list.scrollTop += a.top - b.top - (b.height - a.height) / 2;
  }
  $('search').oninput = () => filter(true);
  $('clear').onclick = () => {
    category = 'all';
    $('search').value = '';
    $('filters').scrollLeft = 0;
    filter(true);
    reveal();
    $('search').focus();
  };
  function details() {
    $('name').textContent = current[language];
    document.title = current[language] + ' · Ajian Motion';
    $('meta').textContent = [groupName(current.group), seconds(current.seconds), current.frames + ' ' + t.frames, t.joints].join('   ·   ');
    $('preview').setAttribute('aria-label', current[language] + ' · ' + t.drag);
    $('duration').textContent = current.seconds.toFixed(2);
    for (const fmt of ['json','bvh']) $(fmt).href = current[fmt];
  }
  let autoNext = new URLSearchParams(location.search).get('play')==='tour';
  function setTour(){
    const copy={en:['Loop one','Play all'],zh:['单条循环','连续播放'],ja:['1件ループ','連続再生']};
    const b=$('tour');b.textContent=copy[language][+autoNext];b.setAttribute('aria-pressed',autoNext);
    label('tour',copy[language][+!autoNext]);
  }
  $('tour').onclick=()=>{autoNext=!autoNext;setTour();};
  function translate() {
    setTour();
    t = translations[language];
    document.documentElement.lang = language === 'zh' ? 'zh-CN' : language;
    $('language').value = language;
    for (const el of document.querySelectorAll('[data-i18n]')) el.textContent = t[el.dataset.i18n];
    for (const id of ['view','previous','next','search','speed','seek']) label(id, t[id]);
    label('share', localFile ? t.shareId : t.share);
    document.querySelector('label[for="url"]').textContent = $('share').title;
    $('filters').setAttribute('aria-label', t.category);
    label('scene', player?.scene === false ? t.showScene : t.hideScene);
    label('expandBtn', document.body.classList.contains('expanded') ? t.close : t.expand);
    $('search').placeholder = t.search;
    filters.forEach((btn, i) => btn.textContent = t.groups[i]);
    for (const [clip, row] of rows) {
      row.querySelector('.clipType').textContent = groupName(clip.group);
      row.querySelector('.clipName').textContent = clip[language];
      row.querySelector('.length').textContent = seconds(clip.seconds);
      row.title = clip[language] + ' · ' + clip.id;
    }
    if (current) details();
    filter(false);
    controls();
  }
  $('preview').addEventListener('characterready',()=>{
    if(!player)return;
    $('modes').hidden=!player.actor;
    $('previewNote').hidden=!player.actor;
    $('noModel').hidden=!player.previewError;
    controls();
  });
  $('language').onchange = event => {
    language = event.target.value;
    try { localStorage.setItem('ajian.gallery.language', language); } catch {}
    translate();
  };

  function showModel(mode) {
    player?.setMode(mode);
    for(const id of ['ajian','skeleton']) $(id).setAttribute('aria-pressed',mode===id);
  }
  $('ajian').onclick=()=>showModel('ajian');
  $('skeleton').onclick=()=>showModel('skeleton');
  $('termsLink').onclick=()=>{
    const article=$('licenseText');
    const scope=document.createElement('p');
    scope.className='scope';
    scope.textContent=t.scope;
    article.replaceChildren(scope);
    for(const line of window.AjianTerms[language].trim().split(/\n+/)){
      const el=document.createElement(line.startsWith('#')?'h3':'p');
      el.textContent=line.replace(/^#+ /,'').replaceAll('**','');
      article.append(el);
    }
    $('termsDialog').showModal();
    article.scrollTop=0;
  };
  let percent=0;
  window.addEventListener('ajian-progress',({detail})=>{
    percent=detail;
    if (!player?.modelDone && (state==='ready'||!player?.clip)) $('status').textContent=t.loadingModel+' '+percent+'%';
  });
  function controls() {
    $('pending').hidden=state!=='loading';
    $('play').disabled = $('seek').disabled = state !== 'ready';
    $('preview').style.visibility = state === 'ready' ? 'visible' : 'hidden';
    $('status').parentElement.classList.toggle('background', state==='ready' && !player.modelDone);
    $('status').textContent = state === 'ready' ? (player.modelDone?'':t.loadingModel+' '+percent+'%') :
      (state==='loading' && !player?.clip && (localFile||document.querySelector('meta[name="ajian-preview"]')) ? t.loadingModel : t[state]);
    $('retry').hidden = state !== 'failed';
    label('play', playing ? t.pause : t.play);
    symbol('play', playing ? 'pauseShape' : 'playShape');
    $('list').classList.toggle('active', playing && !scrubbing);
  }
  function timeline() {
    $('seek').value = time;
    $('seek').style.setProperty('--progress', (time / current.seconds * 100) + '%');
    $('elapsed').textContent = time.toFixed(2);
  }
  function tick(now) {
    if (last) {
      time += Math.min(0.2, (now - last) / 1000) * Number($('speed').value);
      if (time >= current.seconds && autoNext && matches.length > 1) {
        const clip = matches[(matches.indexOf(current)+1)%matches.length];
        history.replaceState(null,'',hash(clip));
        load(clip);return;
      }
      time %= current.seconds;
    }
    last = now;
    player.render(time);
    timeline();
    raf = requestAnimationFrame(tick);
  }
  function playback(run) {
    cancelAnimationFrame(raf);
    playing = run && state === 'ready';
    last = 0;
    if (playing && !scrubbing && !document.hidden) raf = requestAnimationFrame(tick);
    controls();
  }
  async function load(clip) {
    const serial = ++request;
    rows.get(current)?.removeAttribute('aria-current');
    current = clip;
    poseTile($('pending'),clip);
    rows.get(clip).setAttribute('aria-current', 'true');
    state = 'loading';
    $('scene').hidden = true;
    scrubbing = false;
    time = 0;
    $('seek').max = clip.seconds;
    $('feedback').textContent = '';
    details();
    timeline();
    updateSkip();
    playback(false);
    reveal();
    try {
      player ??= new AjianPlayer($('preview'));
      await player.load(clip);
      if (request !== serial) return;
      $('modes').hidden = !player.actor;
      $('previewNote').hidden = !player.actor;
      $('noModel').hidden = !player.previewError;
      $('scene').hidden = !Object.keys(player.clip?.props || {}).length;
      state = 'ready';
      playback(true);
    } catch (error) {
      if (serial !== request || error.name === 'AbortError') return;
      state = 'failed';
      controls();
      console.error(error);
    }
  }
  function go(clip) {
    if (location.hash !== hash(clip)) location.hash = hash(clip);
    if (clip === current && state === 'ready') {
      time = 0;
      playback(true);
    } else load(clip);
  }
  window.addEventListener('hashchange', () => {
    const clip = fromHash();
    if(!belongs(category,clip)){category = 'all';filter(true);}
    if (clip !== current) load(clip);
  });
  function skip(by) {
    const i = matches.indexOf(current);
    const start = i < 0 && by < 0 ? 0 : i;
    if (matches.length) go(matches[(start + by + matches.length) % matches.length]);
  }
  $('previous').onclick = () => skip(-1);
  $('next').onclick = () => skip(1);
  $('retry').onclick = () => load(current);
  $('play').onclick = () => playback(!playing);
  $('view').onchange = event => player?.setView(event.target.value);
  $('scene').onclick = () => {
    player.setScene(!player.scene);
    $('scene').setAttribute('aria-pressed', player.scene);
    label('scene', player.scene ? t.hideScene : t.showScene);
  };
  $('preview').addEventListener('pointermove', event => {
    if ($('preview').hasPointerCapture(event.pointerId)) $('view').value = 'free';
  });
  $('seek').onpointerdown = event => {
    $('seek').setPointerCapture(event.pointerId);
    scrubbing = true;
    playback(playing);
  };
  $('seek').oninput = event => {
    time = Number(event.target.value);
    player.render(time);
    timeline();
  };
  $('seek').onlostpointercapture = () => {
    scrubbing = false;
    playback(playing);
  };
  document.addEventListener('visibilitychange', () => playback(playing));

  function expand() {
    const big = document.body.classList.toggle('expanded');
    $('player').parentElement.querySelector('.info').inert = big;
    document.querySelector('.library').inert = big;
    document.querySelector('header').inert = big;
    symbol('expandBtn', big ? 'close' : 'expand');
    label('expandBtn', big ? t.close : t.expand);
    $('expandBtn').focus();
  }
  $('expandBtn').onclick = expand;
  document.addEventListener('keydown', e => {
    if (e.ctrlKey || e.altKey || e.metaKey || $('copyDialog').open || $('termsDialog').open) return;
    if (e.key === 'Escape' && document.body.classList.contains('expanded')) expand();
    if (e.target.matches('input,select,textarea')) return;
    if (e.key === '/' && !document.body.classList.contains('expanded')) {
      e.preventDefault();
      $('search').focus();
    }
    if (e.code === 'Space' && !e.target.closest('button')) {
      e.preventDefault();
      if (!e.repeat) $('play').click();
    }
  });
  for (const fmt of ['bvh', 'json']) {
    $(fmt).addEventListener('click', async event => {
      if (!localFile || typeof window.ajianDownload !== 'function') return;
      event.preventDefault();
      const item = current;
      try {
        await window.ajianDownload(item, fmt);
      } catch {
        location.href = item[fmt];
      }
    });
  }
  let feedbackTimer;
  $('share').onclick = async () => {
    const value = localFile ? current.id : new URL(hash(current), location.href).href;
    try {
      await navigator.clipboard.writeText(value);
      $('feedback').textContent = localFile ? t.copiedId : t.copied;
      clearTimeout(feedbackTimer);
      feedbackTimer = setTimeout(() => $('feedback').textContent = '', 1800);
    } catch {
      $('url').value = value;
      $('copyDialog').showModal();
      $('url').select();
    }
  };
  translate();
  load(fromHash());
})();
