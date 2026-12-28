{
const $ = s => document.querySelector(s), still = matchMedia('(prefers-reduced-motion: reduce)').matches;
let has3D = true; try { NODE.camera.position; } catch { has3D = false; }

const LATER = STEPS.length - 1, BUILD = LATER - 1;   // the last page shows parts that are not decided; BUILD is the last wiring step
/* ---------- names ---------- */
const pinName = (p, n) => p !== 'esp' ? n : ({GND1:'GND', GND2:'GND', TX2:'TX2 (17)', RX2:'RX2 (16)', VP:'VP (36)', VN:'VN (39)', USB:'USB port'}[n] || n);
function endName(ref, short) {
  if (ref.startsWith('bb:r')) { const [, r] = ref.split(':'), s = r[1], plus = r[2] === 'p';
    const v = s === '1' ? '3.3 V' : '5 V', side = s === '1' ? 'बायाँ' : 'दायाँ';
    return short ? `${v} छेउ ${plus ? '+' : '−'}` : `Breadboard ${side} छेउ (${v}), ${plus ? 'रातो + लाइन' : 'नीलो − लाइन, GND'}`; }
  if (ref.startsWith('bb:')) { const left = 'fghij'.includes(ref[3]), n = ref.slice(4), s = left ? 'बायाँ' : 'दायाँ'; return short ? `${s} ${n}` : `Breadboard ${s} आधा, लाइन ${n}`; }
  const [p, ...r] = ref.split('.'), n = pinName(p, r.join('.')), hide = ['PLUG','CABLE','SMA'].includes(n);
  return short ? (hide ? PARTS[p].nm : n) : PARTS[p].nm + (hide ? '' : ' को ' + n);
}
const COLN = {or:'सुन्तला', red:'रातो', blk:'कालो', vio:'बैजनी', teal:'निलो-हरियो', grn:'हरियो', blu:'नीलो', yel:'पहेँलो', brn:'खैरो', wht:'सेतो', gry:'खरानी'};
const colName = c => COLN[Object.keys(C).find(k => C[k] === c)] || 'कालो';
const code = s => s.replace(/(HAVE_\w+ \d|MOTORS_\w+|BUMPER_PRESSED|EDGE_NO_FLOOR|MIN_POWER|(LEFT|RIGHT)(_ENCODER)?_BACKWARDS|WHEEL_DIAMETER|WHEELS_APART|COUNTS_PER_TURN|config\.h|ls \/dev\/ttyUSB\*|sudo [\w -]+?(python3-serial|\$USER)|python3 sathi_link\.py|bumper: \w+|NOT LOCKED|NO FLOOR|gyro: NO ANSWER|motors: \w+|pull:|sathi_esp32\.ino|sathi-esp32-tx2\.zip)/g, '<code>$1</code>');
const wiresOf = n => W.filter(x => x.s === n);
const real = x => !x.test || x.id === 'usb-laptop';
const buyNote = x => x.k[0] === 'r' && x.k !== 'rj' ? 'Resistor अझै किन्न बाँकी' : [x.a, x.b].map(r => r.split('.')[0]).filter(p => PARTS[p]?.buy).map(p => PARTS[p].nm + ' अझै किन्न बाँकी')[0] || (x.s === 11 ? 'Encoder अझै किन्न बाँकी' : '');

/* ---------- state ---------- */
const st = {step: 0, page: 0, part: null, wire: null, filter: null, play: 0};
let done = new Set(); try { done = new Set(JSON.parse(localStorage.getItem('robot3d-done') || '[]')); } catch {}
const saveDone = () => { try { localStorage.setItem('robot3d-done', JSON.stringify([...done])); } catch {} };
/* USB, adapter and meter leads of a step are part of its test page, not of the wiring pages */
W.forEach(x => { if (x.test && x.id !== 'usb-laptop') x.power = 1; });
const wiring = n => wiresOf(n).filter(x => !x.power);
function pagesOf(n) { return n === 0 || n === LATER ? 1 : wiring(n).length + 2; }
const testPage = () => st.step > 0 && st.step < LATER && st.page === pagesOf(st.step) - 1;
const pageWire = () => st.step > 0 && st.step < LATER && st.page > 0 && !testPage() ? wiring(st.step)[st.page - 1] : null;
const active = () => st.wire || (st.part ? null : pageWire());

const setupOnly = x => /^(monitor|router)/.test(x.b);
function visible(x) {
  const n = st.step === 0 || st.step === LATER ? BUILD : st.step;
  if (x === st.wire) return true;
  if (setupOnly(x) && st.step !== 10) return false;
  if (st.step === 0 || st.step === LATER) return !x.till;
  if (x.test && x.test.includes(n) && testPage()) return true;
  if (x.id === 'usb-laptop') return n === 1 && st.page > 0;
  if (x.power) return false;
  if (x.s < n) return true;
  return x.s === n && (testPage() || wiring(n).indexOf(x) < st.page);
}
function partVisible(id) {
  const p = PARTS[id], n = st.step === 0 ? BUILD : st.step;
  if ((id === 'monitor' || id === 'router') && st.step !== 10 && st.part !== id) return false;
  if (id === 'pack') return n === 9 && st.page === 0;
  return p.st <= n && !(p.till && n > p.till);
}

/* ---------- 3D ---------- */
let R, scene, cam, ctl, wires = [], groups = {}, fly = null, dirty = true, grow = null, dots, halo, labels = [], picks = [];
const V = (x, y, z) => new THREE.Vector3(x, y, z);
function init3D() {
  const view = $('#view');
  R = new THREE.WebGLRenderer({antialias: true, powerPreference: 'high-performance'});
  R.setPixelRatio(Math.min(devicePixelRatio, 2)); R.outputEncoding = THREE.sRGBEncoding; 
  R.shadowMap.enabled = true; R.shadowMap.type = THREE.PCFSoftShadowMap; R.shadowMap.autoUpdate = false;
  view.prepend(R.domElement); $('#wait').remove();
  R.domElement.setAttribute('aria-label', 'रोबोटका पार्ट र तारको 3D मोडल'); R.domElement.setAttribute('role', 'img');
  scene = new THREE.Scene(); scene.background = new THREE.Color('#173a8c');
  cam = new THREE.PerspectiveCamera(32, 1, 1, 600); cam.position.set(0, 130, 120);
  scene.add(new THREE.HemisphereLight('#ffffff', '#c9bda6', .62));
  const sun = new THREE.DirectionalLight('#fff6e8', .62); sun.position.set(-45, 90, 35); sun.castShadow = true;
  Object.assign(sun.shadow.camera, {left:-60, right:60, top:75, bottom:-75, near:10, far:220}); sun.shadow.mapSize.set(2048, 2048); sun.shadow.bias = -.0006; sun.shadow.normalBias = .05; sun.shadow.radius = 3; scene.add(sun);
  const fill = new THREE.DirectionalLight('#dfe8ff', .16); fill.position.set(50, 40, -30); scene.add(fill);
  /* plywood */
  const cv = document.createElement('canvas'); cv.width = 1024; cv.height = 1280; const c = cv.getContext('2d'); c.fillStyle = '#ecd9b2'; c.fillRect(0, 0, 1024, 1280);
  for (let i = 0; i < 130; i++) { c.strokeStyle = `rgba(150,105,50,${.04 + (i * 7 % 10) / 130})`; c.lineWidth = 1 + i % 3; c.beginPath(); const x = (i * 97) % 1024; c.moveTo(x, 0); c.bezierCurveTo(x + 24 * Math.sin(i), 420, x - 30 * Math.cos(i * 2), 850, x + 14 * Math.sin(i * 3), 1280); c.stroke(); }
  c.fillStyle = '#8a6a3a'; c.font = '700 44px Mukta, sans-serif'; c.textAlign = 'center'; c.fillText('▲ रोबोटको अगाडि', 512, 50); c.fillText('रोबोटको पछाडि', 512, 1262);
  const tx = new THREE.CanvasTexture(cv); tx.encoding = THREE.sRGBEncoding; tx.anisotropy = 8;
  const e = new THREE.MeshStandardMaterial({color:'#c9a468', roughness:.9}), base = new THREE.Mesh(new THREE.BoxGeometry(72, 1.6, 92), [e, e, new THREE.MeshStandardMaterial({map: tx, roughness: .85}), e, e, e]);
  base.position.set(0, -.5, 3.5); base.receiveShadow = true; scene.add(base);
  const later = new THREE.Mesh(new THREE.BoxGeometry(72, 1, 25), new THREE.MeshStandardMaterial({color:'#8fa3d6', roughness:.9})); later.position.set(0, -.8, 64); later.receiveShadow = true; scene.add(later); groups.later = later;
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(700, 700), new THREE.ShadowMaterial({opacity:.28})); floor.rotation.x = -Math.PI / 2; floor.position.y = -1.35; floor.receiveShadow = true; scene.add(floor);
  /* parts */
  for (const id in PARTS) { const g = NODE[id]; scene.add(g); const b = new THREE.Box3().setFromObject(g); g.userData.box = b;
    if (PARTS[id].buy) scene.add(g.userData.pad = pad(b));
    const s = b.getSize(V()), m = new THREE.Mesh(new THREE.BoxGeometry(s.x, s.y, s.z), new THREE.MeshBasicMaterial()); b.getCenter(m.position); m.userData.part = id; m.updateMatrixWorld(); g.userData.pick = m; }
  W.forEach(buildWire);
  dots = Array.from({length: 7}, () => { const m = new THREE.Mesh(new THREE.SphereGeometry(1, 12, 8), new THREE.MeshBasicMaterial({color:'#fff6c4', toneMapped:false})); m.visible = false; scene.add(m); return m; });
  ctl = new THREE.OrbitControls(cam, R.domElement); Object.assign(ctl, {enableDamping: !still, dampingFactor:.12, minDistance:9, maxDistance:330, maxPolarAngle:1.5, rotateSpeed:.7, zoomSpeed:.9});
  ctl.addEventListener('change', () => dirty = true); ctl.addEventListener('start', () => fly = null);
  const t = document.createElement('div'); t.className = 'tools'; t.innerHTML = '<button id="fit">फेरि मिलाउने</button>'; view.append(t); $('#fit').onclick = () => frame();
  const f = document.createElement('div'); f.id = 'front'; view.append(f);
  let dn = null; const el = R.domElement;
  el.addEventListener('pointerdown', ev => dn = dn && ev.pointerId !== dn.id ? {id:-1} : {id: ev.pointerId, x: ev.clientX, y: ev.clientY});
  el.addEventListener('pointerup', ev => { if (dn && dn.id === ev.pointerId && Math.hypot(ev.clientX - dn.x, ev.clientY - dn.y) < 8) tap(ev); dn = null; }); el.addEventListener('pointercancel', () => dn = null);
  const ro = new ResizeObserver(() => { const w = view.clientWidth, h = view.clientHeight; if (!w || !h) return; const first = !cam.userData.ok; R.setSize(w, h, false); cam.aspect = w / h; cam.updateProjectionMatrix(); cam.userData.ok = 1; dirty = true; frame(first); }); ro.observe(view);
  requestAnimationFrame(tick);
}
function pad(b) { const s = b.getSize(V()), w = s.x + 2.2, d = s.z + 2.2, cv = document.createElement('canvas'), k = 40; cv.width = w * k; cv.height = d * k; const c = cv.getContext('2d');
  c.fillStyle = 'rgba(255,211,77,.55)'; c.fillRect(0, 0, cv.width, cv.height); c.strokeStyle = '#8a4b00'; c.lineWidth = 14; c.setLineDash([34, 22]); c.strokeRect(12, 12, cv.width - 24, cv.height - 24);
  const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), new THREE.MeshBasicMaterial({map: new THREE.CanvasTexture(cv), transparent:true, depthWrite:false})); m.rotation.x = -Math.PI / 2; b.getCenter(m.position); m.position.y = .33; return m; }

const dash = (() => { let t; return () => { if (!t) { const c = document.createElement('canvas'); c.width = 16; c.height = 1; const x = c.getContext('2d'); x.fillStyle = '#000'; x.fillRect(0, 0, 16, 1); x.fillStyle = '#fff'; x.fillRect(0, 0, 9, 1); t = c; } const m = new THREE.CanvasTexture(t); m.wrapS = THREE.RepeatWrapping; return m; }; })();
function end(ref) { return ref.startsWith('bb:') ? hole(ref) : PIN[ref]; }
function buildWire(x, i) {
  const A = end(x.a), B = end(x.b), g = new THREE.Group(), res = x.k === 'r1k' || x.k === 'r10k', mm = [];
  if (!A || !B) throw Error('pin missing: ' + x.a + ' ' + x.b);
  const M = (c, r = .5, m = 0) => { const o = new THREE.MeshStandardMaterial({color: c, roughness: r, metalness: m, transparent: true}); mm.push(o); return o; };
  let curve, rad = {jump:.2, power:.28, cable:.38, r1k:.06, r10k:.06, screw:.1}[x.k], endB = new THREE.Group(); g.add(endB);
  const p0 = A.p.clone(), p1 = B.p.clone(), dist = p0.distanceTo(p1);
  if (res) { const h = 1.15, q0 = p0.clone().setY(p0.y + h), q1 = p1.clone().setY(p1.y + h);
    curve = new THREE.CatmullRomCurve3([p0.setY(p0.y - .3), q0.clone().setY(q0.y - .15), q0.clone().lerp(q1, .12), q0.clone().lerp(q1, .88), q1.clone().setY(q1.y - .15), p1.setY(p1.y - .3)], false, 'catmullrom', .2);
    const b = new THREE.Group(); b.position.copy(q0).lerp(q1, .5); b.quaternion.setFromUnitVectors(V(0, 1, 0), q1.clone().sub(q0).normalize()); const L = Math.min(1.35, dist * .7); g.add(b);
    const cy = (r, h2, y, c) => { const o = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h2, 18), M(c, .5)); o.position.y = y; o.castShadow = true; b.add(o); };
    cy(.24, L, 0, x.c); cy(.28, L * .2, L * .42, x.c); cy(.28, L * .2, -L * .42, x.c); ['#6b3a1c','#111',x.k === 'r1k' ? '#d21f26' : '#e8801a','#caa13a'].forEach((c, j) => cy(.29, L * .09, (j - 1.4) * L * .2, c));
  } else {
    const E = (P, grp) => { const d = P.d, q = P.p.clone(), look = V(0, 1, 0), put = (geo, c, at, r, m) => { const o = new THREE.Mesh(geo, M(c, r, m)); o.position.copy(q).addScaledVector(d, at); o.quaternion.setFromUnitVectors(look, d); o.castShadow = true; grp.add(o); };
      const bx = (a, b, c2) => new THREE.BoxGeometry(a, b, c2), cy = (r, h) => new THREE.CylinderGeometry(r, r, h, 16);
      switch (P.end) {
        case 'dupont': if (x.k === 'power') { put(cy(.3, 1), '#1b1b1d', .6); return 1.1; } put(bx(.42, 1.35, .42), '#1b1b1d', .7); return 1.4;
        case 'bare': put(cy(.12, .9), '#d8a05a', .2, .3, .7); return .6;
        case 'solder': put(new THREE.SphereGeometry(.34, 12, 8), '#d5d8dc', 0, .3, .8); return .3;
        case 'usba': put(bx(1.3, 1.2, .5), '#d2d5da', .3, .3, .8); put(bx(1.7, 2, .95), x.c, 1.8); return 2.8;
        case 'usbm': put(bx(.95, .8, .35), '#d2d5da', .1, .3, .8); put(bx(1.4, 1.7, .8), x.c, 1.2); return 2;
        case 'barrel': put(cy(.42, 1.1), '#d8c04a', .2, .3, .7); put(cy(.75, 2), '#17181a', 1.6); return 2.6;
        case 'hdmi': put(bx(1.5, 1, .6), '#d2d5da', .1, .3, .8); put(bx(2, 2, 1), '#17181a', 1.5); return 2.5;
        case 'rj45': put(bx(1.3, 1.6, 1.1), '#e9ece9', .5); return 1.3;
      } return 0; };
    const la = E(A, g), lb = E(B, endB), a1 = p0.clone().addScaledVector(A.d, la), b1 = p1.clone().addScaledVector(B.d, lb), pts = [a1];
    const lead = Math.min(2.2, .5 + dist * .08), a2 = a1.clone().addScaledVector(A.d, lead), b2 = b1.clone().addScaledVector(B.d, lead);
    if (x.k === 'screw') { curve = new THREE.LineCurve3(p0.clone(), p1.clone().addScaledVector(B.d, .05)); if (dist < .2) curve = new THREE.LineCurve3(p0, p0.clone().add(V(.6, 0, 0))); }
    else { pts.push(a2);
      if (x.via) x.via.forEach(([vx, vz]) => pts.push(V(vx, .75, vz)));
      else { const low = x.k === 'cable', j = ((i * 37) % 11) / 11 - .5, hgt = low ? .8 : 1.2 + dist * .11 + j * 1.6, sd = low ? 1.5 : dist * .05 * j * 2, dir = b2.clone().sub(a2).setY(0).normalize(), n = V(-dir.z, 0, dir.x);
        for (const f of dist > 9 ? [.25, .5, .75] : [.5]) { const q = a2.clone().lerp(b2, f).addScaledVector(n, sd * Math.sin(f * Math.PI)); q.y = low ? Math.max(.75, q.y * .4) : Math.max(a2.y, b2.y) * .6 + q.y * .4 + hgt * Math.sin(f * Math.PI) * .9; pts.push(q); } }
      pts.push(b2, b1); curve = new THREE.CatmullRomCurve3(pts, false, 'centripetal'); }
  }
  const len = curve.getLength(), seg = Math.max(10, Math.min(90, Math.round(len * 1.6))), geo = new THREE.TubeGeometry(curve, seg, rad, 8), m = M(res ? '#b9bcc2' : x.c, .45);
  if (x.plan && !res) { m.alphaMap = dash(); m.alphaMap.repeat.x = len / 1.8; m.alphaTest = .5; }
  const tube = new THREE.Mesh(geo, m); tube.castShadow = true; g.add(tube); scene.add(g);
  const pick = new THREE.Mesh(new THREE.TubeGeometry(curve, Math.min(seg, 24), res ? .4 : .5, 5), new THREE.MeshBasicMaterial()); pick.userData.wire = x; pick.updateMatrixWorld();
  wires.push({x, g, tube, curve, mm, endB, pick, rad, count: geo.index.count, len});
}
const wo = x => wires[W.indexOf(x)];

/* move the camera so that all points fit; keeps the view direction calm */
function frame(now) {
  if (!R) return; const pts = [], box = b => { for (const x of [b.min.x, b.max.x]) for (const y of [b.min.y, b.max.y]) for (const z of [b.min.z, b.max.z]) pts.push(V(x, y, z)); };
  let el = .98, az = 0, fill = .86; const a = active();
  if (a) { const o = wo(a); for (let i = 0; i <= 10; i++) pts.push(o.curve.getPoint(i / 10)); [a.a, a.b].forEach(r => { const p = end(r).p; for (const s of [-1, 1]) pts.push(V(p.x + s * 2.6, p.y, p.z + s * 2.6)); }); el = 1; az = -.06; fill = .72; }
  else if (st.part) { box(NODE[st.part].userData.box); el = .85; fill = .55; }
  else if (st.filter || st.step === 0) { pts.push(V(-35, 0, -40), V(35, 0, -40), V(-35, 0, 47), V(35, 0, 47)); fill = .97; }
  else if (st.step === LATER) { pts.push(V(-34, 0, 54), V(34, 0, 54), V(-34, 0, 74), V(34, 0, 74), V(0, 6, 60)); fill = .94; }
  else { const ids = new Set(); (testPage() ? W.filter(x => x.s === st.step || x.test?.includes(st.step)) : wiresOf(st.step)).forEach(x => [x.a, x.b].forEach(r => { if (r.startsWith('bb:')) pts.push(hole(r).p); else if (partVisible(r.split('.')[0])) ids.add(r.split('.')[0]); })); ids.forEach(id => box(NODE[id].userData.box)); fill = .9; }
  const dir = V(Math.sin(az) * Math.cos(el), Math.sin(el), Math.cos(az) * Math.cos(el)), z = dir, x = V(0, 1, 0).cross(z).normalize(), y = z.clone().cross(x);
  const tv = Math.tan(cam.fov * Math.PI / 360) * fill, th = tv * cam.aspect; let tgt = new THREE.Box3().setFromPoints(pts).getCenter(V()), D = 0;
  for (let k = 0; k < 6; k++) { let l = 9, r = -9, t = -9, b = 9; D = 12; for (const p of pts) { const q = p.clone().sub(tgt), px = q.dot(x), py = q.dot(y), pz = q.dot(z); D = Math.max(D, Math.abs(px) / th + pz, Math.abs(py) / tv + pz); }
    for (const p of pts) { const q = p.clone().sub(tgt), w = D - q.dot(z); l = Math.min(l, q.dot(x) / w); r = Math.max(r, q.dot(x) / w); b = Math.min(b, q.dot(y) / w); t = Math.max(t, q.dot(y) / w); } tgt.addScaledVector(x, (l + r) / 2 * D).addScaledVector(y, (b + t) / 2 * D); }
  const pos = tgt.clone().addScaledVector(dir, D); cam.near = Math.max(.5, D / 60); cam.updateProjectionMatrix();
  if (now === true || still) { cam.position.copy(pos); ctl.target.copy(tgt); ctl.update(); fly = null; } else fly = {t: 0, p0: cam.position.clone(), t0: ctl.target.clone(), p1: pos, t1: tgt};
  dirty = true;
}

function apply3D(keepCam) {
  if (!R) return; const a = active(), n = st.step;
  for (const id in PARTS) { const v = partVisible(id), g = NODE[id]; g.visible = v; if (g.userData.pad) g.userData.pad.visible = v; }
  groups.later.visible = n === LATER;
  for (const k of ['convA', 'convB']) NODE[k].userData.tape.visible = n === 0 || n > 7 || (n === 7 && testPage());
  for (const o of wires) { const v = visible(o.x); o.g.visible = v; if (!v) continue;
    let op = 1; if (st.filter) op = o.x.t === st.filter || (st.filter === '5v' && o.x.t === 'echo') ? 1 : .07; else if (a) op = o.x === a ? 1 : o.x.s === n && !st.wire ? .28 : .14; else if (st.part) op = touches(o.x, st.part) ? 1 : .1; else if (n && n !== 10 && n !== LATER && !testPage() && o.x.s < n) op = .4;
    o.mm.forEach(m => { m.opacity = op; m.depthWrite = op > .3; }); o.g.children.forEach(c => c.castShadow = op > .3); o.tube.geometry.setDrawRange(0, Infinity); o.endB.visible = true; }
  if (halo) { scene.remove(halo); halo.geometry.dispose(); halo = null; }
  grow = null; dots.forEach(d => d.visible = false);
  if (a) { const o = wo(a); halo = new THREE.Mesh(new THREE.TubeGeometry(o.curve, 60, o.rad + .22, 8), new THREE.MeshBasicMaterial({color:'#ffe36b', transparent:true, opacity:.34, depthWrite:false, toneMapped:false})); halo.renderOrder = 2; scene.add(halo);
    if (!still && !st.wire) { grow = {o, t: 0}; o.tube.geometry.setDrawRange(0, 0); o.endB.visible = false; halo.visible = false; } }
  picks = [...wires.filter(o => o.g.visible && o.mm[0].opacity > .3).map(o => o.pick), ...Object.keys(PARTS).filter(partVisible).map(id => NODE[id].userData.pick)];
  $('#front').textContent = n === 0 ? 'पार्ट वा तार थिच्नुहोस्' : '';
  R.shadowMap.needsUpdate = true; makeLabels(); if (!keepCam) frame(); dirty = true;
}
const touches = (x, p) => [x.a, x.b].some(r => r.startsWith('bb:') ? p === 'bb' : r.split('.')[0] === p);

const FEW = ['esp','bb','sonarF','crash1','irFL','irRL','motorL','motorR','lidar','convB','l298','servo','tx2','adapter','hub'];
function makeLabels() {
  labels.forEach(l => l.e.remove()); labels = []; const a = active(), view = $('#view');
  const L = (txt, cls, pos, pr, id, bg) => { const e = document.createElement(id ? 'button' : 'div'); e.className = 'lb ' + cls; e.textContent = txt; if (bg) e.style.background = bg; if (id) e.onclick = () => showPart(id); view.append(e); labels.push({e, pos, pr, w: 0}); };
  if (a) { const o = wo(a), up = p => p.clone().setY(p.y + 1.9); L(VOLT[a.t].tag, 'volt', o.curve.getPoint(.5).setY(o.curve.getPoint(.5).y + .4), 0, null, VOLT[a.t].c); L(endName(a.a, 1), 'pin', up(end(a.a).p), 1); L(endName(a.b, 1), 'pin', up(end(a.b).p), 1); }
  const ends = a ? [a.a, a.b].map(r => r.startsWith('bb:') ? 'bb' : r.split('.')[0]) : null;
  for (const id in PARTS) { if (!partVisible(id) || (st.step === LATER && PARTS[id].st < LATER)) continue; if (ends && !ends.includes(id)) continue; if (st.part && id !== st.part) continue; if (!a && !st.part && st.step === 0 && view.clientWidth < 560 && !FEW.includes(id)) continue;
    const b = NODE[id].userData.box, p = b.getCenter(V()); p.y = b.max.y + .6; if (a) p.z = b.min.z - .5; if (id === 'bb') p.z = b.max.z - 5;
    const now = PARTS[id].st === st.step || (wiresOf(st.step).some(x => touches(x, id)));
    L(PARTS[id].nm + (PARTS[id].buy === 1 ? ' · किन्न बाँकी' : ''), 'part' + (PARTS[id].buy ? ' buy' : ''), p, now ? 2 : ['esp','tx2','bb','l298','lidar'].includes(id) ? 3 : 4, id); }
  labels.sort((p, q) => p.pr - q.pr); labels.forEach(l => { l.w = l.e.offsetWidth; l.h = l.e.offsetHeight; });
}
const tmp = {};
function placeLabels() {
  const w = $('#view').clientWidth, h = $('#view').clientHeight, used = [[w - 150, h - 60, w, h]], v = tmp.v ||= V();
  for (const l of labels) { v.copy(l.pos).project(cam); let x = (v.x + 1) / 2 * w, y = (1 - v.y) / 2 * h, ok = v.z < 1 && x > 0 && x < w && y > 0 && y < h, r;
    if (ok) { x = Math.max(4, Math.min(w - l.w - 4, x - l.w / 2)); y = Math.max(4, Math.min(h - l.h - 4, y - l.h)); ok = false;
      for (const dy of l.pr < 2 ? [0, -24, 26, -48, 52, -74, 78] : [0, 14, -14, 28, -28, 42]) { r = [x - 2, y + dy - 1, x + l.w + 2, y + dy + l.h + 1]; if (r[1] >= 0 && r[3] <= h && !used.some(u => r[0] < u[2] && r[2] > u[0] && r[1] < u[3] && r[3] > u[1])) { ok = true; y += dy; break; } } }
    l.e.style.visibility = ok ? '' : 'hidden'; if (ok) { used.push(r); l.e.style.transform = `translate(${x.toFixed(1)}px,${y.toFixed(1)}px)`; } }
}
const ray = has3D ? new THREE.Raycaster() : null;
function tap(ev) { const b = R.domElement.getBoundingClientRect(); ray.setFromCamera({x: (ev.clientX - b.left) / b.width * 2 - 1, y: 1 - (ev.clientY - b.top) / b.height * 2}, cam);
  const h = ray.intersectObjects(picks, false)[0]; if (!h) { if (st.part || st.wire) back(); return; } h.object.userData.wire ? showWire(h.object.userData.wire) : showPart(h.object.userData.part); }

let last = 0; const ease = t => t < .5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
function step3D(dt, now) {
  if (fly) { fly.t = Math.min(1, fly.t + dt / 1.1); const k = ease(fly.t); cam.position.lerpVectors(fly.p0, fly.p1, k); ctl.target.lerpVectors(fly.t0, fly.t1, k); if (fly.t === 1) fly = null; dirty = true; }
  ctl.update();
  if (grow) { grow.t += dt; const k = Math.max(0, Math.min(1, (grow.t - .5) / 1.2)); grow.o.tube.geometry.setDrawRange(0, Math.floor(grow.o.count * ease(k) / 3) * 3); if (k === 1) { grow.o.endB.visible = true; halo.visible = true; grow = null; R.shadowMap.needsUpdate = true; } dirty = true; }
  const a = active(); if (a && !grow && !still && !a.plan) { const o = wo(a); const nd = Math.max(2, Math.min(7, Math.round(o.len / 3.5))); dots.forEach((d, i) => { d.visible = i < nd; if (i >= nd) return; d.position.copy(o.curve.getPointAt((now / Math.max(1.6, o.len / 9) + i / nd) % 1)); d.scale.setScalar(o.rad * 1.35); }); dirty = true; }
  if (!still && testPage()) { const s = Math.sin(now * 1.6); if (st.step === 8) NODE.servo.userData.horn.rotation.y = s * .8; if (st.step === 9) for (const m of ['motorL','motorR']) NODE[m].userData.wheel.rotation.x -= dt * (now % 4 < 2 ? 5 : 0); if (st.step === 10) { NODE.tx2.userData.fan.rotation.y += dt * 9; NODE.lidar.userData.head.rotation.y += dt * 6; } dirty = dirty || [8,9,10].includes(st.step) || st.step === 1; }
  const led = NODE.esp.userData.led.material, on = testPage() && (st.step === 1 || st.step === 9) && now % 4 < 2 ? 2.5 : 0; if (led.emissiveIntensity !== on) { led.emissiveIntensity = on; dirty = true; }
}
function tick(ms) { requestAnimationFrame(tick); if (document.hidden) return; const now = ms / 1000, dt = Math.min(.05, now - last); last = now; step3D(dt, now); if (dirty) { dirty = false; R.render(scene, cam); placeLabels(); } }

/* ---------- panel ---------- */
const li = a => a.map(t => `<li>${code(t)}</li>`).join('');
const danger = a => a ? `<div class="danger">${a.map(t => `<p>⚠ ${code(t)}</p>`).join('')}</div>` : '';
const row = x => `<li class="${x === active() ? 'on' : ''}"><button class="go" data-wire="${x.id}"><i style="--c:${x.c}"></i><span>${endName(x.a)} → ${endName(x.b)}</span><b>${VOLT[x.t].tag}</b></button>${real(x) ? `<button class="tick" data-tick="${x.id}" aria-pressed="${done.has(x.id)}" aria-label="जोडेँ">${done.has(x.id) ? '✔' : '○'}</button>` : ''}</li>`;
const rows = l => `<ul class="rows">${l.map(row).join('')}</ul>`;
/* flat map of the part of the breadboard that this wire uses: the exact hole, ringed */
const bbRef = r => { const p = r.split(':'); return p.length === 3 ? BB.xy(p[1], p[2]) : BB.xy(r[3], r.slice(4)); };
function bbMap(x) {
  const ends = [x.a, x.b].filter(r => r.startsWith('bb:')); if (!has3D || !ends.length) return '';
  const pts = ends.map(bbRef), mid = (Math.min(...pts.map(p => p[1])) + Math.max(...pts.map(p => p[1]))) / 2, half = Math.max(3.2, (Math.max(...pts.map(p => p[1])) - Math.min(...pts.map(p => p[1]))) / 2 + 1.6);
  const top = Math.max(-16.5, Math.min(16.5 - 2 * half, mid - half)), bot = top + 2 * half, inn = y => y > top - .3 && y < bot + .3, {at, rail} = BB.rows, C2 = BB.cols; let h = '';
  const dot = (a, b) => { if (inn(b)) h += `<rect x="${(a - .1).toFixed(2)}" y="${(b - .1).toFixed(2)}" width=".2" height=".2" fill="#55524a"/>`; };
  for (const [r, c, lx] of [['r1p','#d9483b',-5.2],['r1n','#2f8fc4',-3.78],['r2p','#d9483b',3.78],['r2n','#2f8fc4',5.2]]) { h += `<path d="M${lx} -15.6V-.5M${lx} .5V15.6" stroke="${c}" stroke-width=".09"/>`; for (let i = 1; i <= 50; i++) dot(C2[r], at(rail(i)));
    h += `<text x="${C2[r]}" y="-15.85" font-size=".7" fill="${c}">${r[2] === 'p' ? '+' : '−'}</text>`; }
  h += '<rect x="-.25" y="-16.5" width=".5" height="33" fill="#d8d2bd"/>';
  for (let k = 0; k < 63; k++) for (const l of 'abcdefghij') dot(C2[l], at(k));
  for (let n = 0; n <= 60; n += 5) for (const [tx, k, rot] of [[-3.32, 61 - n, -90], [3.32, n + 1, 90]]) if (inn(at(k))) h += `<text transform="translate(${tx} ${at(k)}) rotate(${rot})" y=".17" font-size=".48" fill="#444">${n}</text>`;
  [...'jihgfedcba'].forEach(l => h += `<text transform="translate(${C2[l]} -16.1) rotate(180)" y=".14" font-size=".4" fill="#666">${l.toUpperCase()}</text>`);
  const i = W.indexOf(x); W.forEach((o, j) => { if (j < i && o.s <= x.s && !o.power) [o.a, o.b].forEach(r => { if (r.startsWith('bb:')) { const [a, b] = bbRef(r); if (inn(b)) h += `<rect x="${a - .19}" y="${b - .19}" width=".38" height=".38" rx=".06" fill="${o.k[0] === 'r' && o.k !== 'rj' ? '#a98654' : o.c}" opacity=".45"/>`; } }); });
  const col = x.k[0] === 'r' ? '#8a5a1f' : x.c; if (pts.length > 1) h += `<path d="M${pts[0]}L${pts[1]}" stroke="${col}" stroke-width=".16"/>`;
  pts.forEach(([a, b]) => h += `<circle cx="${a}" cy="${b}" r=".5" fill="#ffd34d" stroke="#111" stroke-width=".1"/><rect x="${a - .2}" y="${b - .2}" width=".4" height=".4" rx=".06" fill="${col}"/>`);
  return `<figure class="bbmap"><svg viewBox="-5.5 ${top.toFixed(2)} 11 ${(2 * half).toFixed(2)}" role="img" aria-label="${ends.map(r => endName(r)).join(', ')}" fill="none" text-anchor="middle" font-family="Arial, sans-serif" font-weight="600">${h}</svg><figcaption>तपाईंको breadboard, ठाडो राखेर (माथि बायाँ 60, दायाँ 0)। पहेँलो घेरामा घुसाउने। मधुरो रङमा अघि राखिसकेका तार।</figcaption></figure>`;
}
function wireCard(x) { const n = buyNote(x), r = x.k[0] === 'r';
  return `<div class="wire" style="--c:${x.c}"><p class="v">${VOLT[x.t].tag}</p><div class="ends"><span>बाट</span><b>${endName(x.a)}</b><span>सम्म</span><b>${endName(x.b)}</b></div><p>${x.why}</p></div>${x.hot ? danger(['Echo लाई सिधै ESP32 मा कहिल्यै नजोड्नुहोस्।']) : ''}${n ? `<p class="need">${n}।${x.plan ? ' यो तार अहिले तयार जोडाइ होइन।' : ''}</p>` : ''}
  ${bbMap(x)}
  <p>${r ? 'रङका धर्का: खैरो, कालो, ' + (x.k === 'r1k' ? 'रातो' : 'सुन्तला') + ', सुनौलो। धर्का फरक भए multimeter ले नाप्ने। कुन खुट्टा कता भन्ने फरक पर्दैन।' : 'चित्रमा रङ: ' + colName(x.c) + '। तपाईंको तारको रङ फरक भए पनि pin को नाम मिले पुग्छ।'}</p>
  ${real(x) ? `<button class="big" data-tick="${x.id}" aria-pressed="${done.has(x.id)}">${done.has(x.id) ? '✔ जोडिसकेँ' : 'यो ' + (r ? 'resistor' : 'तार') + ' जोडेँ'}</button>` : ''}`; }

function render(keepCam, keepScroll) {
  const n = st.step, S = STEPS[n], body = $('#body'); let h = '';
  if (st.part) { const p = PARTS[st.part], l = W.filter(x => touches(x, st.part) && (visible(x) || x.s <= Math.max(n, 1) || n === 0));
    h = `<button class="link" data-back>← फर्कने</button><h2>${p.nm}</h2>${p.ph ? `<img class="photo" src="img/${p.ph}.jpg" alt="${p.nm} को तपाईंको फोटो">` : ''}${p.buy ? `<p class="need">${p.buy === 1 ? 'यो पार्ट अझै किन्न बाँकी छ।' : 'यो पार्ट तय भएको वा किनिएको छैन।'}</p>` : ''}<p>${p.d}</p>${p.warn ? danger([p.warn]) : ''}${l.length ? `<h3>यसमा जोडिने तार</h3>${rows(l)}` : ''}`;
  } else if (st.wire) h = `<button class="link" data-back>← फर्कने</button><h2>${st.wire.k[0] === 'r' ? 'Resistor' : 'तार'}, चरण ${st.wire.s}</h2>${wireCard(st.wire)}`;
  else if (n === 0) { const cnt = W.filter(real); h = `<h1>रोबोट वायरिङ 3D गाइड</h1><p>${S.lead}</p>
    <button class="big" data-step="1">चरण 1 बाट बनाउन सुरु गर्ने</button>
    ${danger(['यी तार अझै असली बोर्डमा टेस्ट भएका छैनन्। हरेक चरणको टेस्ट नछोड्नुहोस्।'])}
    <h3>कुन तारमा कति volt</h3><div class="chips">${['3v3','5v','7v5','12v','gnd','sig','usb'].map(k => `<button data-filter="${k}" aria-pressed="${st.filter === k}"><i style="--c:${VOLT[k].c}"></i>${{gnd:'GND, 0 V', sig:'Signal, 3.3 V सम्म', usb:'USB'}[k] || VOLT[k].tag}</button>`).join('')}</div>
    ${st.filter ? rows(W.filter(x => !x.till && (x.t === st.filter || (st.filter === '5v' && x.t === 'echo')))) : ''}
    <h3>सधैं सम्झने</h3><ul><li>तार चलाउनुअघि USB र 12 V adapter दुवै निकाल्नुहोस्।</li><li>सबैको GND एकै ठाउँमा जोडिन्छ। 3.3 V, 5 V, 7.5 V र 12 V का + तार एकअर्कासँग कहिल्यै जोडिँदैनन्।</li><li>धुवाँ, जलेको गन्ध वा धेरै तातो भए तुरुन्त बिजुली निकाल्नुहोस्।</li><li>Adapter एउटै छ। यहाँ त्यो TX2 मा छ, त्यसैले converter, servo र मोटर त्यति बेला चल्दैनन्। Battery पछि तय हुन्छ।</li><li>पहेँलो धर्के घेरा भएका पार्ट अझै किन्न बाँकी छन्।</li></ul>
    <h3>पार्ट खोज्ने</h3><div class="chips">${Object.keys(PARTS).filter(partVisible).map(id => `<button data-part="${id}">${PARTS[id].nm}</button>`).join('')}</div>
    <p>जोडेको: ${cnt.filter(x => done.has(x.id)).length} / ${cnt.length}। यो चिन्ह तपाईंकै फोनमा मात्र रहन्छ।</p>`; }
  else if (n === LATER) h = `<h2>${S.t}</h2><p>${S.lead}</p>${danger(S.danger)}<ul>${li(S.before)}</ul><div class="chips">${Object.keys(PARTS).filter(id => PARTS[id].st === LATER).map(id => `<button data-part="${id}">${PARTS[id].nm}</button>`).join('')}</div><h3>तपाईंसँग छ, तर अहिले नजोड्ने</h3><ul>${li(S.skip)}</ul>`;
  else if (st.page === 0) h = `<h2>चरण ${n}. ${S.t}</h2><p>${S.lead}</p>${danger(S.danger)}${S.need ? `<p class="need"><b>किन्न बाँकी:</b> ${S.need}</p>` : ''}<h3>सुरु गर्नुअघि</h3><ul>${li(S.before)}</ul><h3>यो चरणका ${wiring(n).length} जोडाइ</h3>${rows(wiring(n))}`;
  else if (testPage()) { const ck = n > 1 ? '<p><b>बिजुली लगाउनुअघि:</b> सबै तार सूचीसँग मिलाउने। कुनै खाली टुप्पो अर्को तारमा नछोएको हेर्ने।</p>' : '';
    h = `<h2>चरण ${n}. टेस्ट</h2>${ck}<ol>${li(S.test)}</ol><p class="good">ठीक छ भने: ${code(S.ok)}</p>${S.bad ? `<p><b>नमिले:</b> ${code(S.bad)}</p>` : ''}${n === 7 || n === 8 || n === 9 ? danger([n === 7 ? 'नापिसकेपछि adapter निकाल्नुहोस्, अनि मात्र अर्को चरणमा जानुहोस्।' : 'पहिले USB, अनि मात्र 12 V adapter। निकाल्दा दुवै निकाल्नुहोस्।']) : ''}`; }
  else { const x = pageWire(); h = `<h2>${x.k[0] === 'r' ? 'Resistor' : 'तार'} ${st.page} / ${wiring(n).length}</h2>${wireCard(x)}<h3>चरण ${n} का सबै जोडाइ</h3>${rows(wiring(n))}`; }
  const sc = body.scrollTop; body.innerHTML = h; body.scrollTop = keepScroll ? sc : 0;
  const lastP = testPage() || n === LATER || n === 0, nx = n === LATER ? 'पूरा रोबोट हेर्ने' : n === 0 ? 'चरण 1' : testPage() ? (n === BUILD ? 'पछिका पार्ट' : 'चरण ' + (n + 1)) : st.page === pagesOf(n) - 2 ? 'अब टेस्ट' : st.page === 0 ? 'पहिलो तार' : 'अर्को तार';
  $('#foot').innerHTML = `<button data-prev ${n === 0 ? 'disabled' : ''}>अघिल्लो</button>${lastP ? '' : `<button data-play aria-pressed="${!!st.play}">${st.play ? 'रोक्ने' : 'आफैं चलाउने'}</button>`}<button class="next" data-next>${nx}</button>`;
  $('#nav').innerHTML = STEPS.map((s, i) => { const l = wiring(i), ok = l.length && l.every(x => done.has(x.id)); return `<button data-step="${i}" class="${ok ? 'done' : ''}" aria-current="${i === n}" aria-label="${i ? 'चरण ' + i + ', ' : ''}${s.t}">${i === 0 ? 'पूरा' : i === LATER ? 'पछि' : i === n ? i + '. ' + s.t.split(/, | र | HC/)[0] : i}</button>`; }).join('');
  const c = $('#nav [aria-current=true]'), nv = $('#nav'); nv.scrollLeft = c.offsetLeft - nv.clientWidth / 2 + c.offsetWidth / 2;
  apply3D(keepCam);
}
function stop() { clearInterval(st.play); st.play = 0; }
function go(n, p = 0, hash = true) { st.step = n; st.page = p; st.part = st.wire = st.filter = null; if (hash) { try { history.replaceState(null, '', n ? '#step-' + n : '#all'); } catch {} } render(); }
function next() { if (st.part || st.wire) { st.part = st.wire = null; } if (st.page < pagesOf(st.step) - 1) go(st.step, st.page + 1); else go(st.step === LATER ? 0 : st.step + 1); }
function prev() { if (st.page > 0) go(st.step, st.page - 1); else if (st.step) go(st.step - 1, pagesOf(st.step - 1) - 1); }
function showPart(id) { stop(); st.part = id; st.wire = null; st.filter = null; render(); }
function showWire(x) { stop(); st.wire = x; st.part = null; render(); }
function back() { st.part = st.wire = null; render(); }
document.addEventListener('click', e => { const b = e.target.closest('button'); if (!b) return; const d = b.dataset;
  if (d.tick) { done.has(d.tick) ? done.delete(d.tick) : done.add(d.tick); saveDone(); render(true, true); return; }
  if ('play' in d) { if (st.play) { stop(); render(true, true); } else { st.play = setInterval(() => { if (testPage()) { stop(); render(true, true); return; } next(); }, 4200); st.wire = st.part = null; next(); } return; }
  if (d.wire) { const x = W.find(y => y.id === d.wire), i = wiring(st.step).indexOf(x); stop(); if (i >= 0 && !st.part && st.step) go(st.step, i + 1); else showWire(x); return; }
  if (d.part) return showPart(d.part); if ('back' in d) return back();
  if (d.filter) { st.filter = st.filter === d.filter ? null : d.filter; return render(false, true); }
  if (d.step) { stop(); return go(+d.step); } if ('next' in d) { stop(); return next(); } if ('prev' in d) { stop(); return prev(); } });
document.addEventListener('keydown', e => { if (e.key === 'ArrowRight') { stop(); next(); } else if (e.key === 'ArrowLeft') { stop(); prev(); } else if (e.key === 'Escape') back(); });
const fromHash = () => { const m = location.hash.match(/^#step-(\d+)$/); return m && +m[1] <= LATER ? +m[1] : 0; };
addEventListener('hashchange', () => { if (fromHash() !== st.step) go(fromHash(), 0, false); });

if (has3D) try { init3D(); } catch (e) { console.error(e); R = null; }
if (!R) { const w = $('#wait') || $('#view').appendChild(Object.assign(document.createElement('div'), {id:'wait'})); w.textContent = 'यो फोनमा 3D खुलेन। तलको तारको सूची र चरण भने चल्छन्। Page फेरि खोलेर हेर्नुहोस्।'; }
const hot = self.claude?.hot; try { hot?.snapshot(() => ({step: st.step, page: st.page})); } catch {}
const start = d => { st.step = d?.step ?? fromHash(); st.page = d?.page ?? 0; render(); if (R) frame(true); };
hot?.ready ? hot.ready(start) : start(hot?.data);
/* for checking the page from outside */
self.__guide = {cam(x, z, d) { fly = null; cam.position.set(x, d, z + d * .25); ctl.target.set(x, 0, z); cam.near = 1; cam.updateProjectionMatrix(); ctl.update(); }, st, go, frame, render, showPart, showWire, get wires() { return wires; }, step3D, draw: () => { R.shadowMap.needsUpdate = true; R.render(scene, cam); placeLabels(); }, finish: () => { fly && (fly.t = 1); for (let i = 0; i < 60; i++) step3D(.05, i * .05); }};
}
