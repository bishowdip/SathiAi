/* पार्टका 3D आकार। हरेक पार्टले आफ्ना pin को ठाउँ PIN मा राख्छ; तारहरू data.js को सूचीबाट यिनै ठाउँ जोडेर बन्छन्।
   Units: about 1 cm. x right, z towards the viewer, so the robot's front is at -z and its left is at -x. */
THREE.ColorManagement.legacyMode = false;
const T = THREE, PIN = {}, NODE = {}, SPOT = {};
const mats = {};
const mat = (c, r = .6, m = 0, o = 1) => mats[[c,r,m,o]] ||= new T.MeshStandardMaterial({color:c, roughness:r, metalness:m, transparent:o<1, opacity:o});
const METAL = ['#c9cdd2', .3, .75], GOLD = ['#d9a93a', .35, .7];

function part(id, x, z, y = .3) { const g = new T.Group(); g.position.set(x, y, z); g.name = id; NODE[id] = g; return g; }
function add(g, geo, m, x, y, z, rx = 0, ry = 0, rz = 0) {
  const o = new T.Mesh(geo, Array.isArray(m) && typeof m[0] === 'string' ? mat(...m) : typeof m === 'string' ? mat(m) : m);
  o.position.set(x, y, z); o.rotation.set(rx, ry, rz); o.castShadow = o.receiveShadow = true; g.add(o); return o;
}
const geos = {};
const box = (w, h, d) => geos['b' + [w,h,d]] ||= new T.BoxGeometry(w, h, d);
const cyl = (r, h, r2 = r, n = 28) => geos['c' + [r,h,r2,n]] ||= new T.CylinderGeometry(r, r2, h, n);
/* point p of part g gets a wire leaving in direction d; end: how the wire's tip looks */
function pin(g, id, name, x, y, z, d = [0,1,0], end = 'dupont') {
  PIN[id + '.' + name] = {p: new T.Vector3(x, y, z).add(g.position), d: new T.Vector3(...d).normalize(), end};
}
/* flat board with a drawn top. draw(ctx) works in cm with the origin at the board's middle */
function board(g, w, d, color, draw, y = .5, h = .28) {
  const S = Math.min(90, 1500 / Math.max(w, d)), cv = document.createElement('canvas');
  cv.width = w * S; cv.height = d * S; const c = cv.getContext('2d');
  c.fillStyle = color; c.fillRect(0, 0, cv.width, cv.height); c.scale(S, S); c.translate(w / 2, d / 2);
  c.textAlign = 'center'; c.textBaseline = 'middle'; c.lineWidth = .06;
  c.txt = (s, x, y, size = .5, col = '#fff', rot = 0, al = 'center') => { c.save(); c.translate(x, y); c.rotate(rot); c.fillStyle = col; c.textAlign = al; c.font = `600 ${size}px Arial, sans-serif`; c.fillText(s, 0, 0); c.restore(); };
  c.hole = (x, y, r = .28, ring = '#c9b27a') => { c.fillStyle = ring; c.beginPath(); c.arc(x, y, r, 0, 7); c.fill(); c.fillStyle = '#e9dfc8'; c.beginPath(); c.arc(x, y, r * .6, 0, 7); c.fill(); };
  c.r = (x, y, w, h, col) => { c.fillStyle = col; c.fillRect(x, y, w, h); };
  draw && draw(c);
  const tx = new T.CanvasTexture(cv); tx.encoding = T.sRGBEncoding; tx.anisotropy = 8;
  const side = mat(color, .6), top = new T.MeshStandardMaterial({map: tx, roughness: .55});
  const o = new T.Mesh(new T.BoxGeometry(w, h, d), [side, side, top, side, side, side]);
  o.position.y = y; o.castShadow = o.receiveShadow = true; g.add(o); return o;
}
const legs = (g, w, d, y = .3) => { for (const a of [-1,1]) for (const b of [-1,1]) add(g, cyl(.22, .6, .22, 10), GOLD, a * w, y - .05, b * d); };
/* label plate standing on the table, used for tapes and off-board things */
function plate(g, w, d, bg, fg, lines, x, y, z) {
  const s = new T.Group(); s.position.set(x, y, z); g.add(s);
  board(s, w, d, bg, c => lines.forEach((l, i) => c.txt(l, 0, (i - (lines.length - 1) / 2) * d * .42, d * (lines.length > 1 ? .34 : .6), fg)), 0, .06); return s;
}
const cap = (g, x, z, r, h, y0) => { add(g, cyl(r, h), '#3a3230', x, y0 + h / 2, z); add(g, cyl(r * .98, .06), METAL, x, y0 + h + .03, z); };

/* ---------- ESP32: USB towards the robot's front, chip side up, so 3V3 is on the left and VIN on the right ---------- */
{ const g = part('esp', -.8, -10.5), r = new T.Group(), n = 15, z0 = 5.04, s = .72; r.rotation.y = Math.PI; g.add(r);
  board(g, 7, 12.6, '#14171b', c => {
    ESP_LEFT.forEach((t, i) => c.txt(t, 2.35, z0 - i * s, .44, '#fff', 0, 'right'));
    ESP_RIGHT.forEach((t, i) => c.txt(t, -2.35, z0 - i * s, .44, '#fff', 0, 'left'));
    [[-3,-5.9],[3,-5.9],[-3,5.9],[3,5.9]].forEach(p => c.hole(...p));
    c.txt('ESP32', 0, -1.9, .5); c.txt('DEVKIT V1', 0, -1.4, .32, '#aeb6c0');
    c.txt('EN', .75, -4.35, .24, '#aeb6c0'); c.txt('BOOT', -.7, -4.35, .24, '#aeb6c0');
  }, 1.1);
  legs(g, 3, 5.9, .55);
  add(r, box(2.5, .1, 3.9), '#20252b', 0, 1.3, -3.3); add(r, box(2.4, .45, 2.7), METAL, 0, 1.5, -2.7);
  add(r, box(2.2, .06, .8), GOLD, 0, 1.32, -4.8);
  add(r, box(1, .2, 1), '#111', 0, 1.35, .5); add(r, box(.8, .4, .6), '#111', -.1, 1.4, 3.1);
  for (const a of [-1.15, 1.15]) { add(r, box(.7, .3, .7), METAL, a, 1.4, 5); add(r, cyl(.18, .2), '#111', a, 1.62, 5); }
  add(r, box(1.6, .6, 1.2), METAL, 0, 1.5, 6);
  g.userData.led = add(r, box(.3, .14, .2), new T.MeshStandardMaterial({color:'#3a6fae', emissive:'#2a7bff', emissiveIntensity:0}), 1.3, 1.32, 1);
  const row = (list, x) => { const st = new T.InstancedMesh(box(.2, .7, .2), mat(...GOLD), n), m = new T.Matrix4();
    list.forEach((t, i) => { const z = z0 - i * s; st.setMatrixAt(i, m.makeTranslation(x, 1.5, z)); pin(g, 'esp', t === 'GND' ? (list === ESP_LEFT ? 'GND1' : 'GND2') : t, x, 1.5, z); }); g.add(st); };
  row(ESP_LEFT, 2.95); row(ESP_RIGHT, -2.95);
  pin(g, 'esp', 'USB', 0, 1.5, -6.6, [0,0,-1], 'usbm'); }

/* ---------- Breadboard: drawn after the photo of the user's own board, held upright ----------
   63 rows. Left half J..F, numbers fall from 60; right half E..A, numbers rise from 0. + is the outer line on the left
   edge and the inner line on the right edge. Edge lines: 10 groups of 5 holes, broken in the middle. */
const BB = {x:-.8, z:13.5};
{ const g = part('bb', BB.x, BB.z), cols = {}, top = 'jihgfedcba';
  [...top].forEach((l, i) => cols[l] = i < 5 ? -2.75 + i * .5 : .75 + (i - 5) * .5);
  Object.assign(cols, {r1p:-4.75, r1n:-4.25, r2p:4.25, r2n:4.75});
  const RED = '#d9483b', BLU = '#2f8fc4', at = k => (k - 31) * .5, rail = i => 1 + i + Math.floor((i - 1) / 5), num = (l, n) => 'fghij'.includes(l) ? 61 - n : n + 1;
  board(g, 11, 33, '#f3efdf', c => {
    const dot = (x, y) => c.r(x - .1, y - .1, .2, .2, '#3b3b3b');
    for (const [r, col, lx] of [['r1p',RED,-5.2],['r1n',BLU,-3.78],['r2p',RED,3.78],['r2n',BLU,5.2]]) {
      c.r(lx - .035, -15.6, .07, 15.1, col); c.r(lx - .035, .5, .07, 15.1, col);
      for (let i = 1; i <= 50; i++) dot(cols[r], at(rail(i)));
      for (const y of [-16.05, 16.05]) c.txt(r[2] === 'p' ? '+' : '−', cols[r], y, .7, col);
    }
    for (let k = 0; k < 63; k++) for (const l of top) dot(cols[l], at(k));
    for (let n = 0; n <= 60; n += 5) { c.txt(n, -3.32, at(61 - n), .46, '#555', -Math.PI / 2); c.txt(n, 3.32, at(n + 1), .46, '#555', Math.PI / 2); }
    [...top].forEach((l, i) => { c.txt(l.toUpperCase(), cols[l], -16.1, .4, '#777', Math.PI); c.txt('ABCDEFGHIJ'[i], cols[l], 16.1, .4, '#777'); });
    c.r(-3.62, -16.5, .03, 33, '#d3cdb8'); c.r(3.6, -16.5, .03, 33, '#d3cdb8'); c.r(-.25, -16.5, .5, 33, '#d8d2bd');
  }, .75, 1.5);
  BB.xy = (r, n) => [cols[r], at(r.length > 1 ? rail(+n) : num(r, +n))]; BB.cols = cols; BB.rows = {at, rail};
  g.userData.hole = (r, n) => new T.Vector3(cols[r] + BB.x, 1.8, at(r.length > 1 ? rail(+n) : num(r, +n)) + BB.z);
  plate(g, 3.2, 1.2, '#ef8a17', '#fff', ['3.3 V'], -3.7, 1.54, 14.2); plate(g, 3.2, 1.2, '#d3222a', '#fff', ['5 V'], 3.7, 1.54, 14.2);
}
function hole(ref) { const [, r, n] = ref.split(':').length === 3 ? ref.split(':') : [0, ref.slice(3, 4), ref.slice(4)];
  return PIN[ref] ||= {p: NODE.bb.userData.hole(r, n), d: new T.Vector3(0, 1, 0), end: 'dupont'}; }

/* ---------- sensors ---------- */
const header = (g, id, names, x0, step, y, z, dz) => { add(g, box(names.length * step, .5, .5), '#17181a', x0 + (names.length - 1) * step / 2, y + .1, z);
  names.forEach((n, i) => { add(g, box(.14, .14, 1.3), GOLD, x0 + i * step, y + .1, z + dz * .75); pin(g, id, n, x0 + i * step, y + .1, z + dz * .8, [0,0,dz]); }); };
const smd = (g, y, list) => list.forEach(([x, z]) => add(g, box(.5, .16, .3), '#1a1a1a', x, y, z));

[['crash1', -13.5], ['crash2', -6]].forEach(([id, x]) => { const g = part(id, x, -34);
  board(g, 5.6, 5.4, '#16181b', c => { ['GND','VCC','OUT'].forEach((t, i) => c.txt(t, (i - 1) * .95, 2, .36)); c.txt('Crash Sensor', 0, .9, .5); c.hole(-2.2, 1.9); c.hole(2.2, 1.9); });
  add(g, box(3.6, 1.1, 1.5), '#222427', -.1, 1.2, -1.6); add(g, box(3.8, .1, .5), METAL, .1, 1.1, -2.85, 0, .14); add(g, cyl(.32, .8), METAL, 1.9, 1.1, -3.1);
  smd(g, .72, [[-1.5,0],[1.4,0]]); header(g, id, ['GND','VCC','OUT'], -.95, .95, .7, 2.6, 1); });

[['irFL',-29,-35,1],['irFR',29,-35,1],['irRL',-31,42,-1],['irRR',31,40,-1]].forEach(([id, x, z, s]) => { const g = part(id, x, z);
  const names = s > 0 ? ['OUT','GND','VCC'] : ['VCC','GND','OUT'];
  board(g, 3.4, 7.6, '#1d4f8f', c => { names.forEach((t, i) => c.txt(t, (i - 1) * .95, s * 3, .4)); c.hole(0, s * 1.9, .45, '#143a6b'); });
  add(g, box(1.2, .3, 1.1), '#111', -s * .7, .8, -s * .6); 
  add(g, box(1.5, 1, 1.4), '#2b62c9', s * .75, 1.1, s * .5); add(g, cyl(.38, .1), GOLD, s * .75, 1.65, s * .5);
  smd(g, .7, [[-.9, -s * 2],[.9, -s * 1.6],[-1, s * .8]]);
  for (const [a, m] of [[-.8, new T.MeshStandardMaterial({color:'#dfe9f2', transparent:true, opacity:.6, roughness:.1})], [.8, mat('#0d0d10', .2)]]) {
    add(g, cyl(.5, 1.5), m, a, .8, -s * 4.9, Math.PI / 2); add(g, new T.SphereGeometry(.5, 20, 12), m, a, .8, -s * 5.65); add(g, box(.5, .08, .8), METAL, a, .75, -s * 3.9); }
  header(g, id, names, -.95, .95, .7, s * 3.7, s); });

{ const g = part('gyro', -13, -10), n = ['VCC','GND','SCL','SDA','XDA','XCL','AD0','INT'];
  board(g, 6.4, 5, '#1f55b0', c => { n.forEach((t, i) => c.txt(t, (i - 3.5) * .76, 1.45, .36, '#fff', -Math.PI / 2.6)); c.hole(-2.7, -1.9); c.hole(2.7, -1.9); c.txt('MPU-6050 ?', 0, -1.9, .42, '#cfe0ff'); });
  add(g, box(1.1, .25, 1.1), '#111', 0, .76, -.6); smd(g, .72, [[-1.8,-.4],[1.8,-.4],[1.8,-1]]); header(g, 'gyro', n, -3.5 * .76, .76, .7, 2.4, 1); }

[['sonarL', -20], ['sonarF', 0], ['sonarR', 20]].forEach(([id, x]) => { const g = part(id, x, -26.5), n = ['Vcc','Trig','Echo','Gnd'];
  board(g, 10, 4.6, '#1b5c9e', c => { n.forEach((t, i) => c.txt(t, (i - 1.5) * .85, 1.15, .4, '#fff', -Math.PI / 2)); c.txt('HC-SR04', 0, -.75, .5); [[-4.7,-2],[4.7,-2],[-4.7,2],[4.7,2]].forEach(p => c.hole(...p, .2)); });
  for (const a of [-3.1, 3.1]) { add(g, cyl(1.75, 1.9), METAL, a, 1.55, -.2); add(g, cyl(1.5, .1), ['#4a4d52', .9, .2], a, 2.48, -.2); add(g, cyl(.8, .12), ['#75797f', .8, .3], a, 2.5, -.2);
    const r = add(g, new T.TorusGeometry(1.62, .13, 8, 36), METAL, a, 2.5, -.2, Math.PI / 2); }
  add(g, new T.CapsuleGeometry(.4, 1.5, 4, 12), METAL, 0, .95, -1.6, 0, 0, Math.PI / 2); header(g, id, n, -1.275, .85, .7, 2.2, 1); });

/* ---------- power ---------- */
[['convA', -14, 30, '5.0 V'], ['convB', -14, 22, '7.5 V']].forEach(([id, x, z, v]) => { const g = part(id, x, z);
  board(g, 8.8, 4.5, '#1b4f8f', c => { [['IN+',-1],['IN−',1]].forEach(([t, s]) => c.txt(t, -3.3, s * 1.25, .5)); [['OUT+',-1],['OUT−',1]].forEach(([t, s]) => c.txt(t, 3.25, s * 1.25, .5)); c.hole(-2.4, -1.7, .32); c.hole(2.4, 1.7, .32); });
  cap(g, -3.2, 0, .85, 1.5, .64); cap(g, 3.2, 0, .85, 1.5, .64);
  add(g, box(1.8, .6, 1.5), '#16181a', -1.2, .95, -.7); add(g, box(1.8, .1, .6), METAL, -1.2, .75, -1.7); for (let i = 0; i < 5; i++) add(g, box(.18, .1, .9), METAL, -1.9 + i * .35, .72, .5);
  add(g, box(2, 1.1, 2), '#2b2d31', 1, 1.2, .75); add(g, cyl(.7, .06), '#4a4d53', 1, 1.77, .75);
  add(g, box(2, 1.1, .9), '#2f6fe0', 1, 1.2, -1.45); add(g, cyl(.24, .2), GOLD, .3, 1.8, -1.45);
  for (const [n, sx, sz] of [['IN+',-1,-1],['IN−',-1,1],['OUT+',1,-1],['OUT−',1,1]]) { add(g, box(.7, .08, .6), METAL, sx * 4, .67, sz * 1.8); pin(g, id, n, sx * 4.05, .8, sz * 1.8, [sx, .6, 0], 'solder'); }
  const tape = plate(g, 3.6, 1.1, '#fff3a8', '#222', [id[4] + ' = ' + v], -1.2, 1.35, -.75); tape.userData.tape = 1; g.userData.tape = tape; });

{ const g = part('jack', -26, 26);
  add(g, box(3, 2.4, 3.6), '#1c1d20', 0, 1.3, .6); add(g, cyl(.85, .1), '#000', 0, 1.4, 2.42, Math.PI / 2); add(g, cyl(.22, .5), METAL, 0, 1.4, 2.35, Math.PI / 2);
  add(g, box(3, 1.8, 1.8), '#2f8f4a', 0, 1, -2);
  [['+', -.75], ['−', .75]].forEach(([n, x]) => { add(g, cyl(.42, .1), METAL, x, 1.93, -2); pin(g, 'jack', n, x, 1.2, -2.8, [0, .15, -1], 'bare'); });
  plate(g, 2.8, .8, '#fff', '#111', ['+      −'], 0, 1.95, -1.25);
  pin(g, 'jack', 'PLUG', 0, 1.4, 2.7, [0,0,1], 'barrel'); }

{ const g = part('adapter', -25, 37); add(g, box(4.8, 2.8, 9.6), ['#1b1c1f', .5], 0, 1.4, -.6);
  const s = new T.Group(); s.position.set(0, 2.83, -.6); g.add(s);
  board(s, 3.6, 7.6, '#dfe0de', c => { c.txt('DVE', 0, -2.8, 1.1, '#222'); c.txt('Switching Adapter', 0, -1.9, .36, '#222'); c.txt('OUTPUT', 0, -.7, .5, '#222'); c.txt('+12V  5A', 0, .3, .75, '#b3141b'); c.txt('INPUT 100-240V', 0, 1.6, .4, '#222'); c.txt('CE', 0, 2.7, .8, '#222'); }, 0, .04);
  add(g, cyl(.35, .8), '#111', 0, 1.2, 4.6, Math.PI / 2); pin(g, 'adapter', 'PLUG', .9, 1.2, 4.2, [0,0,1], 'none'); }

{ const g = part('meter', -25.5, 13); add(g, box(6.4, 1.8, 10), '#f2c21a', 0, .9, 0); 
  const s = new T.Group(); s.position.set(0, 1.83, 0); g.add(s);
  board(s, 5.6, 9.2, '#26282c', c => { c.r(-2.4, -4.1, 4.8, 2.6, '#cfdcc4'); c.txt('5.00', 0, -2.75, 1.9, '#1a231a'); c.txt('DC V', 1.6, -1, .5, '#fff'); c.txt('V    Ω    A', 0, 3.1, .5, '#fff'); }, 0, .04);
  add(g, cyl(1.4, .5), '#111', 0, 2.05, .8); add(g, box(.25, .1, 1.3), '#fff', 0, 2.33, .5);
  pin(g, 'meter', '+', 1.4, 2, 4.4, [.3,.5,1]); pin(g, 'meter', '−', -1.4, 2, 4.4, [.3,.5,1]); }

/* ---------- box: servo and lid switch ---------- */
{ const g = part('servo', -.5, 37); const b = ['#2456c4', .35];
  add(g, box(4.4, 3.6, 2.4), b, 1, 1.8, 0); add(g, box(6.6, .4, 2.4), b, 1, 2.6, 0); add(g, cyl(1.15, .7), b, 2, 3.9, 0); add(g, cyl(.6, .7), b, .9, 3.9, 0); add(g, cyl(.4, .5), '#f4f4f0', 2, 4.4, 0);
  const h = new T.Group(); h.position.set(2, 4.7, 0); g.add(h); add(h, box(4.6, .3, .8), '#f4f4f0', 1.4, 0, 0); g.userData.horn = h;
  add(g, box(1.6, .7, 2.6), '#151618', -4.4, .4, 0);
  [['खैरो', .8, 'brn'], ['रातो', 0, 'red'], ['सुन्तला', -.8, 'or']].forEach(([n, z, c]) => {
    const p = [[-3.6,.4,z],[-2.8,.7,z*.7],[-1.9,1,z*.4],[-1.1,1.2,z*.3]].map(v => new T.Vector3(...v));
    add(g, new T.TubeGeometry(new T.CatmullRomCurve3(p), 12, .16, 6), C[c], 0, 0, 0); pin(g, 'servo', n, -5.2, .4, z, [-1,0,0]); }); }

{ const g = part('lid', -12, 40); add(g, box(5, 2.4, 1.7), '#26282c', 0, 1.9, 0); add(g, box(5.2, .12, .8), METAL, .3, 3.5, 0, 0, 0, .12); add(g, box(.5, .4, .5), '#c33', 1, 3.2, 0);
  [['COM', -1.8], ['NO', 0], ['NC', 1.8]].forEach(([n, x]) => { add(g, box(.5, .9, .12), METAL, x, .4, 0); pin(g, 'lid', n, x, .5, -.3, [0,.2,-1], 'bare'); });
  plate(g, 5, .8, '#fff', '#111', ['COM   NO   NC'], 0, .06, 1.5); }

/* ---------- motors ---------- */
{ const g = part('l298', 12.6, 10);
  board(g, 8.6, 8.6, '#c4161c', c => {
    ['ENA','IN1','IN2','IN3','IN4','ENB'].forEach((t, i) => c.txt(t, -2.6, 1 + i * .58, .4, '#fff', 0, 'left'));
    [[-3.9,-3.9],[3.9,-3.9],[-3.9,3.9],[3.9,3.9]].forEach(p => c.hole(...p, .25)); });
  legs(g, 3.9, 3.9, .1);
  const blu = ['#2456c4', .45], k = [2.2, 0, 0];
  add(g, box(2.2, 1.7, 3), blu, -3, 1.5, -1.55); add(g, box(2.4, 1.7, 1.6), blu, -.2, 1.5, -3.5); add(g, box(2.4, 1.7, 1.6), blu, -.2, 1.5, 3.5);
  ['12V','GND','5V'].forEach((t, i) => { const z = -2.5 + i * .95; add(g, cyl(.3, .08), METAL, -3.7, 2.38, z); plate(g, 1.3, .8, '#fff', '#111', [t], -2.65, 2.38, z); pin(g, 'l298', t, -4, 1.2, z, [-1,.15,0], 'bare'); });
  [['OUT1',-.75,-1],['OUT2',.35,-1],['OUT3',-.75,1],['OUT4',.35,1]].forEach(([t, x, s]) => { add(g, cyl(.3, .08), METAL, x, 2.38, s * 3.75); pin(g, 'l298', t, x, 1.2, s * 4.2, [0,.15,s], 'bare'); });
  plate(g, 2.4, .6, '#fff', '#111', ['OUT1 OUT2'], -.2, 2.38, -2.95); plate(g, 2.4, .6, '#fff', '#111', ['OUT3 OUT4'], -.2, 2.38, 2.95);
  ['ENA','IN1','IN2','IN3','IN4','ENB'].forEach((t, i) => { const z = 1 + i * .58; add(g, box(.16, .9, .16), GOLD, -3.4, 1, z); pin(g, 'l298', t, -3.4, 1.3, z, [-.75,1,0]); });
  add(g, box(3, .5, 5.4), '#17181b', 2.6, .9, 0); for (let i = 0; i < 5; i++) add(g, box(.3, 4, 5.4), '#1d1f23', 1.6 + i * .55, 2.8, 0);
  add(g, box(.6, 3, 3.2), '#101114', 1.05, 2.2, 0); cap(g, .1, -1, .75, 1.6, .64); cap(g, -.5, 1, .55, 1.3, .64); add(g, box(.5, .6, .6), '#222', -1.9, .95, -.05); }

[['motorL', -27, -1], ['motorR', 27, 1]].forEach(([id, x, s]) => { const g = part(id, x, -5), y = 4.4, yl = ['#f5c400', .45];
  add(g, box(2.7, 3.2, 6.4), yl, 0, y, 1); add(g, cyl(1.5, 2.4), yl, 0, y, -3.2, Math.PI / 2); add(g, cyl(1.35, 2), METAL, 0, y, -5, Math.PI / 2); add(g, cyl(1.2, .5), '#222', 0, y, -6.1, Math.PI / 2); add(g, box(.7, .5, 1), yl, 0, y, 4.6);
  add(g, box(3.4, 2.5, 4.4), '#c79a63', 0, 1.25, 1);
  const wh = new T.Group(); wh.position.set(s * 4, y, 2); g.add(wh); g.userData.wheel = wh;
  add(wh, new T.TorusGeometry(3.4, .95, 14, 40), ['#1a1a1b', .95], 0, 0, 0, 0, Math.PI / 2); add(wh, cyl(3.4, 1.9), ['#1a1a1b', .95], 0, 0, 0, 0, 0, Math.PI / 2);
  add(wh, cyl(2.7, 2), '#1f1f20', 0, 0, 0, 0, 0, Math.PI / 2); for (let i = 0; i < 5; i++) add(wh, box(2.1, 5, .7), yl, 0, 0, 0, i * Math.PI / 5); add(wh, cyl(.7, 2.3), yl, 0, 0, 0, 0, 0, Math.PI / 2);
  for (let i = 0; i < 24; i++) { const a = i / 24 * Math.PI * 2; add(wh, box(1.9, .3, .45), '#0f0f10', 0, Math.cos(a) * 4.3, Math.sin(a) * 4.3, a); }
  [['1', -.7], ['2', .7]].forEach(([n, a]) => pin(g, id, n, a, y + .5, -6.4, [0,.4,-1], 'solder')); });

{ const g = part('pack', -20, -12); add(g, box(6.6, 1.2, 6.4), '#17181a', 0, .6, 0);
  for (let i = 0; i < 4; i++) { const z = -2.3 + i * 1.53, f = i % 2 ? 1 : -1; add(g, cyl(.72, 5.2), '#1f4fc0', 0, 1.35, z, 0, 0, Math.PI / 2); add(g, cyl(.73, 1.2), '#d3372a', f * 1.4, 1.35, z, 0, 0, Math.PI / 2); add(g, cyl(.25, .4), METAL, f * 2.8, 1.35, z, 0, 0, Math.PI / 2); } }

/* encoders: not bought, no model chosen. Only a stand-in shape; no power pins on purpose */
[['encL', -28, 7, 1], ['encR', 28, 7, -1]].forEach(([id, x, z, s]) => { const g = part(id, x, z);
  add(g, box(5, 1.6, 5), '#3a4050', 0, .8, 0); add(g, cyl(1.9, .8), ['#aeb4bd', .4, .5], 0, 2, 0); add(g, cyl(.45, 1.4), METAL, 0, 3, 0);
  for (let i = 0; i < 16; i++) { const a = i / 16 * Math.PI * 2; add(g, box(.5, .05, .16), '#17181a', Math.cos(a) * 1.4, 2.42, Math.sin(a) * 1.4, 0, -a); }
  ['A','B'].forEach((n, i) => { const dz = -1 + i * 2; add(g, box(.9, .14, .14), GOLD, s * 2.9, 1, dz); pin(g, id, n, s * 3, 1, dz, [s, .15, 0]); plate(g, .9, .8, '#fff', '#111', [n], s * 2, 1.64, dz); }); });

/* ---------- Jetson ---------- */
{ const g = part('tx2', 14.2, 32), W2 = 17, y = .9;
  add(g, box(W2 + 1, .5, W2 + 1), '#0d0e10', 0, .25, 0);
  board(g, W2, W2, '#101215', c => { c.fillStyle = '#c9b27a'; for (let i = 0; i < 160; i++) c.fillRect(-8 + (i * 7.3 % 16), -8 + (i * 3.71 % 16), .18, .1); c.txt('JETSON TX2', -4.6, 7.8, .7); [[-8,-8],[8,-8],[-8,8],[8,8]].forEach(p => c.hole(...p, .3)); c.txt('DISPLAY CONNECTOR', 2.3, 6.8, .4, '#cfd4da'); }, y);
  add(g, box(9, .4, 5.4), METAL, -.5, 1.4, -3.4); for (let i = 0; i < 12; i++) add(g, box(8.8, 1.3, .16), METAL, -.5, 2.2, -5.9 + i * .45);
  add(g, box(4.2, 1.5, 4.2), '#17181b', .8, 2.3, -3.4); const f = new T.Group(); f.position.set(.8, 3.1, -3.4); g.add(f); add(f, cyl(.7, .2), '#2a2c30', 0, 0, 0); for (let i = 0; i < 7; i++) { const b = new T.Group(); b.rotation.y = i * .9; f.add(b); add(b, box(1.2, .06, .7), '#3a3d43', 1.15, 0, 0, .5); } g.userData.fan = f;
  add(g, box(8.6, .25, 7), '#15181c', 2, 2, 4.4); add(g, box(.7, .6, 4.2), '#0a0a0b', 0, 2.3, 4.4); add(g, box(1.2, 1, 1.2), '#e6e6e2', 1.6, 2.5, 7.2); add(g, cyl(.35, .3), '#111', 1.6, 3.1, 7.2);
  add(g, box(1.2, .7, 6), '#0b0b0c', -7.6, 1.4, 3); add(g, box(1.2, .8, 3), '#0b0b0c', -5.8, 1.4, -5.6); for (let i = 0; i < 4; i++) { add(g, box(.6, .3, .6), METAL, -7.6, 1.2, -6.6 + i * 1.2); add(g, cyl(.18, .2), '#d8432e', -7.6, 1.45, -6.6 + i * 1.2); }
  [[-6,6],[-4.4,6.8],[-5,-1]].forEach(([a, b]) => cap(g, a, b, .5, .9, 1.04));
  const port = (n, z, w, h, end, c = METAL) => { add(g, box(1.8, h, w), c, 7.9, 1.05 + h / 2, z); add(g, box(.1, h * .6, w * .75), '#0a0a0b', 8.82, 1.05 + h / 2, z); pin(g, 'tx2', n, 8.9, 1.05 + h / 2, z, [1,0,0], end); };
  port('LAN', -7, 1.7, 1.5, 'rj45'); port('HDMI', -3.6, 1.7, .8, 'hdmi'); port('USB', -1, 1.6, .9, 'usba'); 
  add(g, box(1.1, 1.3, 3.2), METAL, 7.8, 1.7, 2.9); for (const [n, z] of [['ANT1', 2.1], ['ANT2', 3.7]]) { add(g, cyl(.32, .8, .32, 12), GOLD, 8.6, 1.8, z, 0, 0, Math.PI / 2); pin(g, 'tx2', n, 9, 1.8, z, [1,0,0], 'none'); }
  add(g, box(1.6, 1.2, 1.3), '#0c0c0e', 7.9, 1.6, 6.6); pin(g, 'tx2', '12V', 8.8, 1.6, 6.6, [1,0,0], 'barrel');
  g.userData.led = add(g, box(.3, .1, .2), new T.MeshStandardMaterial({color:'#5f7', emissive:'#3f6', emissiveIntensity:0}), -7, 1.12, -1.6); }

[['ant1', 34.1, 0], ['ant2', 35.7, 1]].forEach(([id, z, i]) => { const g = part(id, 24.8, z);
  add(g, cyl(.45, 1), GOLD, 0, 1.8, 0, 0, 0, Math.PI / 2); const s = new T.Group(); s.position.set(.5, 1.8, 0); s.rotation.z = -.95 + i * .25; g.add(s); add(s, cyl(.42, 9, .55), '#141416', 0, 4.8, 0); add(s, cyl(.6, 1.3), '#141416', 0, .4, 0);
  pin(g, id, 'SMA', -.6, 1.8, 0, [-1,0,0], 'none'); });

{ const g = part('lidar', 17.5, -9); add(g, box(6.6, 2.4, 6.6), ['#1b1c1e', .6], 0, 1.2, 0); for (const a of [-1,1]) for (const b of [-1,1]) add(g, cyl(.35, .1), METAL, a * 2.7, 2.43, b * 2.7);
  add(g, cyl(2.4, .9), '#0e0f10', 0, 2.8, 0); const h = new T.Group(); h.position.y = 4; g.add(h); add(h, cyl(3, 1.6, 2.8), ['#26282b', .25, .2], 0, 0, 0); add(h, cyl(2.9, .1), '#33363a', 0, .85, 0); add(h, box(1.6, .7, .3), ['#5a1016', .2], 0, 0, 2.85); g.userData.head = h;
  pin(g, 'lidar', 'CABLE', 0, 1, 3.4, [0,0,1], 'none'); }

{ const g = part('lusb', 20, 3); board(g, 3, 4.6, '#1f9a5a', c => { c.hole(-.9, .9, .3); c.txt('LIDAR', .2, -.3, .5); }); add(g, box(2.6, 1.1, 1.3), '#f1f1ec', 0, 1.1, -2); add(g, box(1.7, .7, 1.8), METAL, 0, 1, 2);
  pin(g, 'lusb', 'PLUG', 0, 1.1, -2.7, [0,0,-1], 'none'); pin(g, 'lusb', 'USB', 0, 1, 2.9, [0,0,1], 'usba'); }

{ const g = part('hub', 26, 15); add(g, box(9, 1.6, 4), '#2c2f36', 0, .9, 0); for (let i = 0; i < 4; i++) add(g, box(1.5, .7, .2), METAL, -3 + i * 2, 1, -2.02); plate(g, 7, 1.4, '#2c2f36', '#fff', ['USB hub'], 0, 1.74, 0);
  pin(g, 'hub', '1', -1, 1, -2.1, [0,0,-1], 'usba'); pin(g, 'hub', '2', -3, 1, -2.1, [0,0,-1], 'usba'); pin(g, 'hub', 'TX2', 4.6, 1, 0, [1,0,0], 'none'); }

{ const g = part('laptop', 26, 14.5); add(g, box(13, .5, 8.6), ['#b9bdc4', .4, .4], 0, .3, 0);
  const k = new T.Group(); k.position.set(0, .57, 0); g.add(k); board(k, 11.6, 7, '#9fa4ad', c => { for (let r = 0; r < 4; r++) for (let i = 0; i < 11; i++) c.r(-5.4 + i, -3.1 + r * .95, .8, .72, '#26282d'); c.r(-1.8, 1.2, 3.6, 1.9, '#8a8f99'); }, 0, .03);
  const s = new T.Group(); s.position.set(0, .5, -4.4); s.rotation.x = Math.PI / 2 - .35; g.add(s);
  board(s, 13, 8, '#15181f', c => { c.r(-6, -3.5, 12, 7, '#0f3b4f'); c.txt('Serial Monitor  115200', -5.5, -2.8, .6, '#9fd8e8', 0, 'left'); ['> test', 'motors: off', '> go'].forEach((t, i) => c.txt(t, -5.5, -1.3 + i * 1.1, .8, '#fff', 0, 'left')); }, -4 + 4, .25); s.children[0].position.z = -4;
  pin(g, 'laptop', 'USB', -6.5, .5, 1, [-1,0,0], 'usba'); }

for (const [id, x, z, t] of [['monitor', 42, 22, 'Monitor'], ['router', 42, 9, 'Router']]) { const g = part(id, x, z, -.4);
  if (id === 'monitor') { add(g, box(.6, 7, 10), '#17181b', 0, 6, 0); add(g, box(.1, 6, 9), '#1f5b8f', -.33, 6, 0); add(g, box(3, .4, 4), '#17181b', 0, .2, 0); add(g, box(.5, 3, 1), '#17181b', .2, 1.6, 0); pin(g, id, 'HDMI', -.3, 3, 2, [-1,-.2,0], 'none'); }
  else { add(g, box(5, 1.4, 6.5), '#e9e9e6', 0, .7, 0); for (const a of [-2.4, 2.4]) add(g, cyl(.2, 5), '#e9e9e6', 2, 3.4, a); add(g, box(.05, .2, 3), '#2bb15a', -2.52, .8, 0); pin(g, id, 'LAN', -2.5, .7, 2.2, [-1,0,0], 'rj45'); } }

/* ---------- not decided yet ---------- */
{ const z1 = 58, z2 = 69, G = (id, x, z) => part(id, x, z);
  let g = G('battery', -25, z1); add(g, box(9, 3.4, 5), '#3b6fb5', 0, 1.7, 0); add(g, cyl(.25, 2.5), '#d3222a', 4.9, 2.2, -.7, 0, 0, 1.2); add(g, cyl(.25, 2.5), '#111', 4.9, 2.2, .7, 0, 0, 1.2); plate(g, 7, 2, '#3b6fb5', '#fff', ['? V'], 0, 3.45, 0);
  g = G('mainsw', -12, z1); add(g, box(4.4, 2, 3.4), '#222', 0, 1, 0); add(g, box(2.6, .8, 1.8), '#c22', 0, 2.2, 0, 0, 0, .15);
  g = G('fuses', 0, z1); add(g, box(6.6, 1.4, 4.4), '#26282c', 0, .7, 0); ['#c33','#36b','#e8b400'].forEach((c, i) => add(g, box(1.2, 1.6, .6), c, -2 + i * 2, 2, 0));
  g = G('relay', 12, z1); add(g, box(4, 3.6, 4), '#1d1f23', 0, 1.8, 0); plate(g, 3.4, 1.4, '#eee', '#111', ['RELAY'], 0, 3.65, 0);
  g = G('estop', 25, z1); add(g, box(5, 2.6, 5), '#f2c21a', 0, 1.3, 0); add(g, cyl(1.2, 1.2), '#222', 0, 3.1, 0); add(g, cyl(2, 1, 1.7), ['#d8131b', .35], 0, 4.1, 0);
  g = G('conv5', -25, z2); add(g, box(7, 1.6, 4), '#c9cdd2', 0, .8, 0); plate(g, 5, 1.4, '#fff', '#111', ['5 V 5 A'], 0, 1.65, 0);
  g = G('driver', -12, z2); add(g, box(7.5, .3, 5.5), '#1f7a45', 0, .7, 0); add(g, box(6, 1.4, 1.2), '#2f9f55', 0, 1.5, 2); for (const a of [-2, 0, 2]) cap(g, a, -1, .6, 1.3, .85);
  g = G('realmot', 2, z2); for (const a of [-2.6, 2.6]) { add(g, cyl(1.9, 5), METAL, a, 2, .5, Math.PI / 2); add(g, cyl(1.9, 2), '#8a8f96', a, 2, -3, Math.PI / 2); add(g, cyl(.35, 1.6), METAL, a, 2, -4.6, Math.PI / 2); }
  g = G('camera', 17, z2); add(g, box(9, 2.6, 1.8), '#24272d', 0, 2.2, 0); for (const a of [-3.2, 0, 3.2]) { add(g, cyl(.8, .3), '#0a0a0c', a, 2.2, .95, Math.PI / 2); add(g, cyl(.4, .1), ['#2a4d7a', .1], a, 2.2, 1.13, Math.PI / 2); } add(g, box(2, 1, 2), '#24272d', 0, .5, 0);
}
