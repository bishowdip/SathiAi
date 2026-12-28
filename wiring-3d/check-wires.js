// verify the wire list against config.h and the guide (guide facts read from the guide text)
const fs=require('fs');const {W,PARTS,STEPS,VOLT,ESP_LEFT,ESP_RIGHT}=require('./data.js');
const cfg=fs.readFileSync(__dirname+'/../esp32-tx2/esp32/sathi_esp32/config.h','utf8');
const g=fs.readFileSync(__dirname+'/../wiring-guide/README.md','utf8').replace(/`/g,'');
let bad=0;const ok=(c,m)=>{if(!c){bad++;console.log('FAIL',m)}};
const num=n=>{const m=cfg.match(new RegExp('\\b'+n+'\\s*=\\s*([^;,]+)'));return m[1].trim()};
const arr=n=>cfg.match(new RegExp(n+'\\[\\d\\] = \\{([^}]*)'))[1].split(',').map(x=>+x);
const pin=n=>n==16?'RX2':n==17?'TX2':'D'+n;
// nets: union-find over wires (not resistors), breadboard columns and rails
const P={};const f=x=>P[x]===undefined?(P[x]=x):P[x]===x?x:(P[x]=f(P[x]));const u=(a,b)=>P[f(a)]=f(b);
const node=x=>{if(!x.startsWith('bb:'))return x;let m=x.match(/^bb:(r\d[pn]):(\d+)$/);if(m)return m[1]+(+m[2]>25?'low':'');m=x.match(/^bb:([a-j])(\d+)$/);return ('abcde'.includes(m[1])?'U':'L')+m[2]};
const res=[];const inUse=W.filter(w=>!w.test||w.id=='usb-laptop'); 
for(const w of W){ if(w.k[0]=='r'&&/^r\d+k$/.test(w.k)){res.push([node(w.a),node(w.b),w.k]);continue}
  if(w.t=='usb'||w.t=='data'||w.t=='cable'||w.t=='meter'||/PLUG|\.12V$/.test(w.a+w.b)&&w.k=='cable')continue; u(node(w.a),node(w.b));}
u('esp.GND1','esp.GND2');
const same=(a,b,m)=>ok(f(a)===f(b),`${a} should join ${b} ${m||''}`), diff=(a,b)=>ok(f(a)!==f(b),`${a} must NOT join ${b}`);
const e=n=>'esp.'+pin(n);
same(e(num('BUMPER_PIN')),'crash1.OUT');same(e(num('BUMPER_PIN')),'crash2.OUT');
arr('EDGE_PINS').forEach((p,i)=>same(e(p),['irFL','irFR','irRL','irRR'][i]+'.OUT'));
['L','F','R'].forEach((k,i)=>{same(e(num('SONAR_TRIGGER')),'sonar'+k+'.Trig');const E='sonar'+k+'.Echo',D=e(arr('SONAR_ECHO')[i]);diff(E,D);
 const r=res.filter(x=>x[2]=='r1k');const r1=r.find(x=>f(x[0])==f(E));ok(r1&&f(r1[1])==f(D),k+' R1');const r2=r.find(x=>f(x[0])==f(D));ok(r2,'R2');const r3=r.find(x=>f(x[0])==f(r2[1]));ok(r3&&f(r3[1])==f('esp.GND1'),k+' R3 to GND');
 ok(new Set([E,D,r2[1],'esp.GND1'].map(f)).size==4,'divider nets distinct');same('sonar'+k+'.Vcc','esp.VIN')});
same(e(num('GYRO_SDA').split(',')[0]),'gyro.SDA');same(e(22),'gyro.SCL');ok(/GYRO_SCL = 22/.test(cfg),'scl');
same(e(num('LOCK_PIN')),'servo.सुन्तला');same(e(num('LID_PIN')),'lid.NO');same('lid.COM','esp.GND1');
[['LEFT_A','IN1'],['LEFT_B','IN2'],['RIGHT_A','IN3'],['RIGHT_B','IN4'],['MOTOR_ENABLE','ENA'],['MOTOR_ENABLE','ENB']].forEach(([a,b])=>same(e(num(a)),'l298.'+b));
{const r=res.find(x=>x[2]=='r10k'&&f(x[0])==f(e(32)));ok(f(r[0])==f(e(32))&&f(r[1])==f('esp.GND1'),'10K')}
[['LEFT_ENCODER_A','encL.A'],['LEFT_ENCODER_B','encL.B'],['RIGHT_ENCODER_A','encR.A'],['RIGHT_ENCODER_B','encR.B']].forEach(([a,b])=>{const n=+num(a),D='esp.'+({36:'VP',39:'VN'}[n]||'D'+n);same(D,b);
 const r=res.filter(x=>x[2]=='r10k'&&x.slice(0,2).some(q=>f(q)==f(D)));ok(r.length==1&&r[0].slice(0,2).some(q=>f(q)==f('esp.3V3')),a+' 10K to 3V3')});
ok(W.filter(x=>x.s==11).every(x=>x.plan),'encoder wires are plan');ok(!W.some(x=>/^enc[LR]\.(?![AB]$)/.test(x.a+'')),'no encoder power wire');
['crash1','crash2','irFL','irFR','irRL','irRR','gyro'].forEach(p=>{same(p+'.VCC','esp.3V3');same(p+'.GND','esp.GND1')});
['sonarL.Gnd','sonarF.Gnd','sonarR.Gnd','convA.OUT−','convB.OUT−','l298.GND','servo.खैरो'].forEach(p=>same(p,'esp.GND1'));
same('convA.OUT+','servo.रातो');same('convB.OUT+','l298.12V');
['A','B'].forEach(k=>{same('jack.+','conv'+k+'.IN+');same('jack.−','conv'+k+'.IN−')});
same('l298.OUT1','motorL.1');same('l298.OUT2','motorL.2');same('l298.OUT3','motorR.1');same('l298.OUT4','motorR.2');
const plus=['esp.3V3','esp.VIN','convA.OUT+','convB.OUT+','jack.+','esp.GND1'];plus.forEach((a,i)=>plus.slice(i+1).forEach(b=>diff(a,b)));
// no two DIFFERENT esp pins joined; 5V reaches no signal pin
const all=[...ESP_LEFT,...ESP_RIGHT].filter((x,i,a)=>x!='GND').map(x=>'esp.'+x);all.forEach((a,i)=>all.slice(i+1).forEach(b=>diff(a,b)));
all.filter(x=>!/3V3|VIN/.test(x)).forEach(a=>['esp.3V3','esp.VIN','esp.GND1','convA.OUT+','convB.OUT+','jack.+'].forEach(b=>diff(a,b)));
// one wire per hole, screws may take two
const cnt={};{const h={};W.forEach(w=>[w.a,w.b].forEach(x=>{if(x.startsWith('bb:')){h[x]=(h[x]||0)+1;ok(h[x]==1,'hole twice '+x)}}))}W.forEach(w=>[w.a,w.b].forEach(x=>cnt[x]=(cnt[x]||0)+1));for(const k in cnt)if(cnt[k]>1)console.log('shared',k,cnt[k]);
W.forEach(w=>{ok(VOLT[w.t],'volt '+w.t);[w.a,w.b].forEach(x=>{if(!x.startsWith('bb:'))ok(PARTS[x.split('.')[0]],x)})});
// guide text cross-check
['Echo बायाँ \\| resistor हुँदै D23','Echo अगाडि \\| resistor हुँदै D19','Echo दायाँ \\| resistor हुँदै D18','अगाडि बायाँ \\| D4','अगाडि दायाँ \\| D13','पछाडि बायाँ \\| D14','पछाडि दायाँ \\| D5','IN1 \\| D27','IN2 \\| D33','IN3 \\| D25','IN4 \\| D26','SCL \\| D22','SDA \\| D21','सुन्तला \\| D15','NO \\| D12','12V \\| Converter B'].forEach(r=>ok(new RegExp(r).test(g),'guide text '+r));
console.log('wires',W.length,'per step',STEPS.map((s,i)=>W.filter(w=>w.s==i).length).join(' '),'problems',bad);
