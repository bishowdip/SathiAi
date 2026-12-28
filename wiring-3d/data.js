/* सबै जोडाइ यही एउटा सूचीमा छन्। 3D मोडल, स्टेप र "यो पार्टका तार" तीनैवटा यहीँबाट बन्छन्।
   Single source of truth: the 3D wires, the steps and the part cards are all drawn from WIRES.

   Wire: [step, from, to, kind of voltage, colour, look, why, extra]
   from/to: "part.PIN", or a breadboard hole "bb:row:number"
     r1p r1n = left edge plus/minus (3.3 V), r2p r2n = right edge plus/minus (5 V), counted from the top;
     1-25 are above the break in the printed lines, 26-50 below it
     f..j + number = left half (printed 60 at the top), a..e + number = right half (printed 0 at the top)
   extra.test: the wire is seen only on the test page of these steps (USB and adapter are unplugged while wiring)
   extra.plan: not finished wiring, a part is still missing */
const ESP_LEFT = ['EN','VP','VN','D34','D35','D32','D33','D25','D26','D27','D14','D12','D13','GND','VIN'];
const ESP_RIGHT = ['D23','D22','TX0','RX0','D21','D19','D18','D5','TX2','RX2','D4','D2','D15','GND','3V3'];

const VOLT = {
  '3v3': {tag:'3.3 V', name:'3.3 V बिजुली', c:'#e07b00'},
  '5v':  {tag:'5 V', name:'5 V बिजुली', c:'#d3222a'},
  '7v5': {tag:'7.5 V', name:'7.5 V बिजुली', c:'#a3195b'},
  '12v': {tag:'12 V', name:'12 V बिजुली', c:'#7d0d12'},
  'gnd': {tag:'0 V', name:'GND, माइनस (0 V)', c:'#1b1b1b'},
  'sig': {tag:'3.3 V सम्म', name:'Signal, 3.3 V सम्म', c:'#1463c0'},
  'echo':{tag:'5 V signal', name:'Echo, 5 V signal', c:'#d3222a'},
  'mot': {tag:'7.5 V भन्दा कम', name:'मोटरको तार, 7.5 V भन्दा कम', c:'#a3195b'},
  'usb': {tag:'5 V + data', name:'USB, 5 V र data', c:'#1c8a3c'},
  'data':{tag:'data मात्र', name:'Data मात्र, बिजुली दिने तार होइन', c:'#5a6270'},
  'cable':{tag:'आफ्नै cable', name:'पार्टको आफ्नै cable', c:'#5a6270'},
  'meter':{tag:'नाप्ने तार', name:'Multimeter को नाप्ने तार', c:'#5a6270'}
};

const C = {or:'#ef8a17', red:'#d8232a', blk:'#1d1d1f', vio:'#8a3ab9', teal:'#0a8f94', grn:'#1f9d4c', blu:'#1f6fd6', yel:'#f0c419', brn:'#8b5a2b', wht:'#eceae4', gry:'#8d939c'};

const W = [];
const w = (s,a,b,t,c,k,why,x={}) => W.push({s,a,b,t,c:C[c]||c,k,why,...x});

/* 1 */
w(1,'laptop.USB','esp.USB','usb','wht','cable','यही cable ले प्रोग्राम पठाउँछ र ESP32 लाई बिजुली दिन्छ।',{id:'usb-laptop',test:[2,3,4,5,6,8,9],till:9,via:[[18.3,13],[18.3,-13],[11,-20.6],[3,-21.4]]});
/* 2 */
w(2,'esp.3V3','bb:r1p:2','3v3','or','jump','बायाँ छेउको रातो + लाइनभरि 3.3 V पुर्‍याउँछ।');
w(2,'esp.GND2','bb:r1n:4','gnd','blk','jump','बायाँ छेउको नीलो − लाइनलाई GND बनाउँछ।');
w(2,'esp.VIN','bb:r2p:2','5v','red','jump','दायाँ छेउको रातो + लाइनभरि 5 V पुर्‍याउँछ। USB लगाउँदा मात्र 5 V आउँछ।');
w(2,'esp.GND1','bb:r2n:4','gnd','blk','jump','दायाँ छेउको नीलो − लाइनलाई GND बनाउँछ।');
/* 3 */
[['crash1','j50',11,13],['crash2','i50',18,20]].forEach(([p,h,v,g])=>{
  w(3,p+'.OUT','bb:'+h,'sig','vio','jump','ठोक्किएको खबर ल्याउँछ। दुवै sensor को OUT breadboard को एउटै छोटो लाइनमा भेटिन्छ।');
  w(3,p+'.VCC','bb:r1p:'+v,'3v3','or','jump','Sensor लाई 3.3 V दिन्छ। 5 V छेउमा कहिल्यै होइन।');
  w(3,p+'.GND','bb:r1n:'+g,'gnd','blk','jump','Sensor को माइनस।');
});
w(3,'bb:f50','esp.TX2','sig','vio','jump','दुवै crash sensor को खबर ESP32 को TX2 (17) pin मा लैजान्छ।');
/* 4 */
[['irFL','D4',1,2],['irFR','D13',4,1],['irRL','D14',22,21],['irRR','D5',24,22]].forEach(([p,d,v,g])=>{
  w(4,p+'.VCC','bb:r1p:'+v,'3v3','or','jump','Sensor लाई 3.3 V दिन्छ।');
  w(4,p+'.GND','bb:r1n:'+g,'gnd','blk','jump','Sensor को माइनस।');
  w(4,p+'.OUT','esp.'+d,'sig','teal','jump','भुइँ छ कि छैन भन्ने खबर ESP32 लाई दिन्छ।');
});
/* 5 */
w(5,'gyro.VCC','bb:r1p:8','3v3','or','jump','Sensor लाई 3.3 V दिन्छ।');
w(5,'gyro.GND','bb:r1n:9','gnd','blk','jump','Sensor को माइनस।');
w(5,'gyro.SCL','esp.D22','sig','grn','jump','ESP32 र sensor सँगै चल्ने ताल मिलाउँछ।');
w(5,'gyro.SDA','esp.D21','sig','yel','jump','घुमाइ र ढल्काइको अंक ल्याउँछ।');
/* 6 */
/* Echo rows count down (60, 56, 52): the left half's printed numbers fall from the top. The third resistor ends on the left edge's GND */
[['sonarL','D23',60,6,7,'b15',7],['sonarF','D19',48,8,9,'c15',17],['sonarR','D18',38,10,11,'d15',25]].forEach(([p,d,c,v,g,t,n])=>{
  w(6,p+'.Vcc','bb:r2p:'+v,'5v','red','jump','यो sensor लाई 5 V चाहिन्छ, त्यसैले दायाँ छेउमा जान्छ।');
  w(6,p+'.Gnd','bb:r2n:'+g,'gnd','blk','jump','Sensor को माइनस।');
  w(6,p+'.Trig','bb:'+t,'sig','blu','jump','आवाज पठाउने आदेश। तीनैवटाको Trig एउटै छोटो लाइनमा भेटिन्छ।');
  w(6,p+'.Echo','bb:f'+c,'echo','vio','jump','यहाँ 5 V आउँछ! यो तार ESP32 मा होइन, breadboard को खाली लाइनमा मात्र जान्छ।',{hot:1});
  w(6,'bb:h'+c,'bb:h'+(c-4),'echo','#d9b98a','r1k','पहिलो 1K resistor। Echo को लाइनबाट बिचको लाइनसम्म।',{hot:1});
  w(6,'bb:i'+(c-4),'bb:i'+(c-8),'sig','#d9b98a','r1k','दोस्रो 1K resistor। बिचको लाइनबाट अर्को खाली लाइनसम्म।');
  w(6,'bb:j'+(c-8),'bb:r1n:'+n,'sig','#d9b98a','r1k','तेस्रो 1K resistor। त्यही लाइनबाट बायाँ छेउको GND सम्म।');
  w(6,'bb:f'+(c-4),'esp.'+d,'sig','vio','jump','बिचको लाइनमा 5 V घटेर करिब 3.3 V भइसक्यो। अब मात्र ESP32 मा जान्छ।');
});
w(6,'bb:e15','esp.RX2','sig','blu','jump','तीनैवटा Trig लाई ESP32 को RX2 (16) pin मा जोड्छ।');
/* 7 */
[['A'],['B']].forEach(([k])=>{
  w(7,'jack.+','conv'+k+'.IN+','12v','red','power','Adapter को +12 V converter '+k+' मा लैजान्छ।');
  w(7,'jack.−','conv'+k+'.IN−','gnd','blk','power','Adapter को माइनस converter '+k+' मा लैजान्छ।');
});
w(7,'adapter.PLUG','jack.PLUG','12v','#26262a','cable','12 V adapter को गोलो plug। तार जोडिसकेपछि मात्र लगाउने।',{id:'adapter-jack',test:[7,8,9],till:9});
w(7,'meter.+','convA.OUT+','meter','red','jump','Multimeter को रातो तार OUT+ मा छुवाउने।',{test:[7],till:7});
w(7,'meter.−','convA.OUT−','meter','blk','jump','Multimeter को कालो तार OUT− मा छुवाउने।',{test:[7],till:7});
/* 8 */
w(8,'convA.OUT+','servo.रातो','5v','red','power','Servo लाई converter A को 5.0 V दिन्छ, ESP32 को होइन।');
w(8,'convA.OUT−','servo.खैरो','gnd','blk','power','Servo को माइनस।');
w(8,'esp.D15','servo.सुन्तला','sig','or','jump','कति घुम्ने भन्ने आदेश। सुन्तला भए पनि यो 3.3 V बिजुलीको तार होइन।');
w(8,'convA.OUT−','bb:r1n:15','gnd','blk','jump','Converter A र ESP32 को GND एउटै बनाउँछ। यो नभए servo ले आदेश बुझ्दैन।');
w(8,'esp.D12','lid.NO','sig','grn','jump','ढक्कन बन्द छ कि छैन थाहा दिन्छ। बिचमा अरू केही नराख्ने।');
w(8,'lid.COM','bb:r1n:23','gnd','blk','jump','Switch को अर्को खुट्टा GND मा।');
/* 9 */
w(9,'esp.D27','l298.IN1','sig','blu','jump','बायाँ मोटरको पहिलो आदेश।');
w(9,'esp.D33','l298.IN2','sig','teal','jump','बायाँ मोटरको दोस्रो आदेश।');
w(9,'esp.D25','l298.IN3','sig','vio','jump','दायाँ मोटरको पहिलो आदेश।');
w(9,'esp.D26','l298.IN4','sig','brn','jump','दायाँ मोटरको दोस्रो आदेश।');
w(9,'esp.D32','bb:e22','sig','grn','jump','दुवै मोटर खोल्ने वा बन्द गर्ने आदेश, breadboard को खाली लाइनमा।');
w(9,'bb:b22','l298.ENA','sig','grn','jump','त्यही आदेश ENA मा। पहिले ENA को jumper निकाल्ने।');
w(9,'bb:a22','l298.ENB','sig','grn','jump','त्यही आदेश ENB मा। पहिले ENB को jumper निकाल्ने।');
w(9,'bb:d22','bb:d26','sig','#d9b98a','r10k','10K resistor। ESP32 सुरु हुँदा मोटर बन्द राख्छ।');
w(9,'bb:a26','bb:r2n:22','gnd','blk','jump','10K resistor को अर्को छेउलाई GND मा जोड्छ।');
w(9,'convB.OUT+','l298.12V','7v5','red','power','Pin मा "12V" लेखिए पनि यहाँ converter B को 7.5 V जान्छ।');
w(9,'convB.OUT−','l298.GND','gnd','blk','power','मोटरको बिजुली फर्कने माइनस तार।');
w(9,'l298.GND','bb:r2n:14','gnd','blk','jump','L298N र ESP32 को GND एउटै बनाउँछ। Screw मा दुई तार सँगै कस्ने।');
w(9,'l298.OUT1','motorL.1','mot','blu','power','बायाँ मोटर। तपाईंको मोटरको तार रातो र कालो छ, तर यो कालो GND होइन।');
w(9,'l298.OUT2','motorL.2','mot','teal','power','बायाँ मोटरको अर्को तार। उल्टो घुमे प्रोग्राममा मिलाउन सकिन्छ।');
w(9,'l298.OUT3','motorR.1','mot','vio','power','दायाँ मोटर।');
w(9,'l298.OUT4','motorR.2','mot','brn','power','दायाँ मोटरको अर्को तार।');
/* 10 */
w(10,'ant1.SMA','tx2.ANT1','data','gry','screw','सुनौलो connector मा हातले मात्र कस्ने।');
w(10,'ant2.SMA','tx2.ANT2','data','gry','screw','सुनौलो connector मा हातले मात्र कस्ने।');
w(10,'tx2.HDMI','monitor.HDMI','data','#26262a','cable','Monitor मा चित्र देखाउँछ। Setup गर्दा मात्र चाहिन्छ।');
w(10,'tx2.LAN','router.LAN','data','wht','cable','Router बाट internet दिन्छ। Setup गर्दा मात्र चाहिन्छ।');
w(10,'lidar.CABLE','lusb.PLUG','cable','#26262a','cable','Lidar को आफ्नै cable हरियो adapter को सेतो socket मा जान्छ। तार हातले नजोड्ने।');
w(10,'lusb.USB','hub.1','usb','#26262a','cable','Hub किनेपछिको जोडाइ। अहिले यसलाई एक्लै सिधै TX2 को USB मा लगाउने।',{plan:1});
w(10,'esp.USB','hub.2','usb','wht','cable','Hub किनेपछिको जोडाइ। अहिले यसलाई एक्लै सिधै TX2 को USB मा लगाउने।',{plan:1,via:[[3,-21.4],[10.5,-19.5],[12.4,-12],[12.6,1],[17.7,6],[21,9.3]]});
w(10,'hub.TX2','tx2.USB','usb','#26262a','cable','Hub किनेपछिको जोडाइ। TX2 मा ठूलो USB port एउटा मात्र छ।',{plan:1});
w(10,'adapter.PLUG','tx2.12V','12v','#26262a','cable','TX2 को बिजुली। सबैभन्दा अन्तिममा लगाउने।',{id:'adapter-tx2',via:[[-25,46.8],[8,47.6],[27,46.8]]});
/* 11: encoder किनिएको छैन, model तय छैन। त्यसैले plan, र यसको बिजुलीको तार सूचीमा छैन */
w(11,'bb:r1p:25','bb:r1p:26','3v3','or','jump','रातो लाइन बिचमा टुटेको छ। यो सानो तारले माथिको 3.3 V तलको आधामा पुर्‍याउँछ।',{plan:1});
[['encL','VP','VN',27,28,23,31,'बायाँ'],['encR','D34','D35',19,35,15,38,'दायाँ']].forEach(([p,pa,pb,ca,ra,cb,rb,side])=>{
  [['A',pa,ca,ra,'yel'],['B',pb,cb,rb,'grn']].forEach(([n,d,c,r,col])=>{
    w(11,p+'.'+n,'bb:f'+c,'sig',col,'jump',side+' encoder को '+n+' signal, breadboard को खाली लाइनसम्म।',{plan:1});
    w(11,'bb:j'+c,'bb:r1p:'+r,'sig','#d9b98a','r10k','10K resistor। यो लाइनलाई 3.3 V तिर तान्छ। ESP32 भित्र यी pin का लागि resistor छैन। 5 V छेउमा कहिल्यै नजोड्ने।',{plan:1});
    w(11,'bb:g'+c,'esp.'+d,'sig',col,'jump','पाङ्ग्रा घुमेको गन्ती ESP32 लाई दिन्छ।',{plan:1});
  });
});
W.forEach(x=>x.id=x.id||x.a+'>'+x.b);

/* पार्ट: nm नाम, ph फोटो, st देखिने पहिलो स्टेप, buy किन्न बाँकी, d के हो, warn सावधानी */
const PARTS = {
  esp:{nm:'ESP32',st:1,ph:'esp',d:'सानो कम्प्युटर। Sensor पढ्छ र मोटरलाई आदेश दिन्छ। खतरा आउँदा आफैं मोटर रोक्छ।',warn:'Signal pin मा 3.3 V मात्र। 5 V ले बिगार्न सक्छ। TX2 र RX2 यसका pin का नाम हुन्, Jetson TX2 कम्प्युटर होइन। फोटोमा यसको पछाडिपट्टि देखिन्छ।'},
  laptop:{nm:'Laptop',st:1,till:9,d:'प्रोग्राम पठाउने र टेस्ट हेर्ने कम्प्युटर।'},
  bb:{nm:'Breadboard',st:2,ph:'bb',d:'प्वालमा तार घुसाएर जोड्ने बोर्ड। छेउका लामा लाइनले बिजुली बाँड्छन्। बिचका 5 प्वालका छोटा लाइन भित्रै जोडिएका हुन्छन्।',warn:'तपाईंको बोर्डका छेउका लाइन बिचमा टुटेका छन्। त्यसैले बिजुलीका तार माथिल्लो आधामा मात्र राख्ने। दायाँ र बायाँ लाइनका नम्बर उल्टा छन्: बायाँ माथि 60 बाट घट्छ, दायाँ माथि 0 बाट बढ्छ।'},
  crash1:{nm:'Crash sensor 1',st:3,ph:'crash',d:'सानो थिचिने switch। रोबोट ठोक्किँदा थिचिन्छ र मोटर बन्द हुन्छ।',warn:'यसलाई D12 मा कहिल्यै नजोड्ने।'},
  crash2:{nm:'Crash sensor 2',st:3,ph:'crash',d:'सानो थिचिने switch। रोबोट ठोक्किँदा थिचिन्छ र मोटर बन्द हुन्छ।',warn:'यसलाई D12 मा कहिल्यै नजोड्ने।'},
  irFL:{nm:'Infrared अगाडि बायाँ',st:4,ph:'ir',d:'भुइँतिर हेर्छ। भुइँ नदेखिए रोबोट रोकिन्छ। भुइँबाट करिब 3 cm माथि राख्ने।'},
  irFR:{nm:'Infrared अगाडि दायाँ',st:4,ph:'ir',d:'भुइँतिर हेर्छ। भुइँ नदेखिए रोबोट रोकिन्छ। भुइँबाट करिब 3 cm माथि राख्ने।'},
  irRL:{nm:'Infrared पछाडि बायाँ',st:4,ph:'ir',d:'भुइँतिर हेर्छ। भुइँ नदेखिए रोबोट रोकिन्छ। भुइँबाट करिब 3 cm माथि राख्ने।'},
  irRR:{nm:'Infrared पछाडि दायाँ',st:4,ph:'ir',d:'भुइँतिर हेर्छ। भुइँ नदेखिए रोबोट रोकिन्छ। भुइँबाट करिब 3 cm माथि राख्ने।'},
  gyro:{nm:'Motion sensor',st:5,ph:'gyro',d:'रोबोट घुमेको र ढल्किएको थाहा पाउँछ। 8 pin मध्ये 4 वटा मात्र जोड्ने, बाँकी खाली।',warn:'यो MPU-6050 हो भन्ने अनुमान हो। टेस्टले पक्का गर्छ।'},
  sonarL:{nm:'HC-SR04 बायाँ',st:6,ph:'sonar',d:'कान नसुन्ने आवाज पठाएर अगाडिको चिज कति टाढा छ नाप्छ।',warn:'Echo pin बाट 5 V आउँछ। Resistor बिना ESP32 मा नजोड्ने।'},
  sonarF:{nm:'HC-SR04 अगाडि',st:6,ph:'sonar',d:'कान नसुन्ने आवाज पठाएर अगाडिको चिज कति टाढा छ नाप्छ।',warn:'Echo pin बाट 5 V आउँछ। Resistor बिना ESP32 मा नजोड्ने।'},
  sonarR:{nm:'HC-SR04 दायाँ',st:6,ph:'sonar',d:'कान नसुन्ने आवाज पठाएर अगाडिको चिज कति टाढा छ नाप्छ।',warn:'Echo pin बाट 5 V आउँछ। Resistor बिना ESP32 मा नजोड्ने।'},
  adapter:{nm:'12 V adapter',st:7,ph:'adapter',d:'भित्ताको बिजुलीलाई 12 V बनाउँछ, 5 A सम्म। TX2 वा converter, एक पटकमा एउटा मात्र चलाउँछ।',warn:'12 V कहिल्यै सिधै ESP32 मा नजोड्ने।'},
  jack:{nm:'Barrel jack',st:7,buy:1,d:'Adapter को गोलो plug छिर्ने socket। दुई screw मा + र − तार कसिन्छ।',warn:'अझै किनिएको छैन। Female, screw भएको माग्ने। + र − बोर्डमा हेरेर multimeter ले पक्का गर्ने।'},
  convA:{nm:'Converter A',st:7,ph:'conv',d:'12 V लाई 5.0 V मा घटाउँछ। Servo का लागि।',warn:'पहिले multimeter ले 5.0 V मिलाउने। यसको 5 V लाई ESP32 को VIN वा breadboard को 5 V छेउमा नजोड्ने।'},
  convB:{nm:'Converter B',st:7,ph:'conv',d:'12 V लाई 7.5 V मा घटाउँछ। L298N को टेस्टका लागि।',warn:'पहिले multimeter ले 7.5 V मिलाउने।'},
  meter:{nm:'Multimeter',st:7,till:7,buy:1,d:'Volt नाप्ने यन्त्र। नाप्दा DC volt मा राख्ने।',warn:'अझै किनिएको छैन। यो नभई चरण 7 नगर्ने।'},
  servo:{nm:'Servo',st:8,ph:'servo',d:'पार्सल बाकसको ढक्कन बन्द राख्ने सानो मोटर। दुई मध्ये एउटा मात्र जोड्ने, अर्को जगेडा।',warn:'पहिलो पटक ढक्कनमा नबाँध्ने, अचानक घुम्छ।'},
  lid:{nm:'Lid switch',st:8,buy:1,d:'ढक्कन बन्द हुँदा थिचिने खाली lever switch। COM र NO खुट्टा मात्र प्रयोग हुन्छ।',warn:'अझै किनिएको छैन। यसको ठाउँमा crash sensor बोर्ड राखे ESP32 सुरु नै नहुन सक्छ।'},
  l298:{nm:'L298N',st:9,ph:'l298',d:'ESP32 को सानो आदेशलाई मोटर घुमाउने ठूलो बिजुलीमा बदल्छ। टेस्टका लागि मात्र।',warn:'कालो धातु तातो हुन सक्छ। 5V लेखिएको screw खाली राख्ने। असली रोबोटका लागि कमजोर छ।'},
  motorL:{nm:'बायाँ मोटर',st:9,ph:'motor',d:'पहेँलो gear मोटर र पाङ्ग्रा। टेस्टका लागि मात्र।',warn:'टेस्ट गर्दा पाङ्ग्रा हावामा राख्ने।'},
  motorR:{nm:'दायाँ मोटर',st:9,ph:'motor',d:'पहेँलो gear मोटर र पाङ्ग्रा। टेस्टका लागि मात्र।',warn:'टेस्ट गर्दा पाङ्ग्रा हावामा राख्ने।'},
  pack:{nm:'4-cell pack',st:9,till:9,ph:'pack',d:'चारवटा cell, करिब 6 V। एउटा मोटर 2 सेकेन्ड घुमाएर जाँच्न मात्र।',warn:'रातो र कालो तार एकअर्कासँग नछुवाउने। L298N मा यो होइन, converter B लगाउने।'},
  tx2:{nm:'Jetson TX2',st:10,ph:'tx2',d:'रोबोटको मुख्य कम्प्युटर। नक्सा बनाउँछ र ESP32 लाई कता जाने भन्छ। सानो camera यसैमा जोडिएको छ।',warn:'पहिले menu बाट Shut down, अनि मात्र बिजुली निकाल्ने।'},
  ant1:{nm:'Wi-Fi antenna 1',st:10,ph:'ant',d:'TX2 को Wi-Fi बलियो बनाउँछ।'},
  ant2:{nm:'Wi-Fi antenna 2',st:10,ph:'ant',d:'TX2 को Wi-Fi बलियो बनाउँछ।'},
  lidar:{nm:'RPLIDAR C1',st:10,ph:'lidar',d:'घुमेर laser ले वरिपरि नाप्छ, नक्सा बनाउन।',warn:'माथिको पारदर्शी film निकाल्ने।'},
  lusb:{nm:'Lidar USB adapter',st:10,ph:'lusb',d:'Lidar लाई USB मा जोड्ने सानो हरियो बोर्ड।'},
  hub:{nm:'Powered USB hub',st:10,buy:1,d:'एउटा USB port लाई धेरै बनाउँछ। आफ्नै बिजुली भएको चाहिन्छ।',warn:'अझै किनिएको छैन। नआउन्जेल TX2 को USB मा एक पटकमा एउटा मात्र लगाउने।'},
  monitor:{nm:'Monitor',st:10,d:'TX2 को चित्र हेर्न, setup गर्दा मात्र।'},
  router:{nm:'Router',st:10,d:'Internet, setup गर्दा मात्र।'},
  encL:{nm:'Encoder बायाँ',st:11,buy:1,d:'पछाडिको बायाँ पाङ्ग्रा कति घुम्यो गन्छ। यो नभई रोबोट आफैं हिँड्न सक्दैन। Model तय भएको छैन, त्यसैले आकार नमुना मात्र हो।',warn:'यसको बिजुली र GND तार model छानेपछि मात्र तय हुन्छ। अहिले अनुमानले नजोड्ने।'},
  encR:{nm:'Encoder दायाँ',st:11,buy:1,d:'पछाडिको दायाँ पाङ्ग्रा कति घुम्यो गन्छ। यो नभई रोबोट आफैं हिँड्न सक्दैन। Model तय भएको छैन, त्यसैले आकार नमुना मात्र हो।',warn:'यसको बिजुली र GND तार model छानेपछि मात्र तय हुन्छ। अहिले अनुमानले नजोड्ने।'},
  battery:{nm:'मुख्य battery',st:12,buy:2,d:'प्रकार तय भएको छैन। Frame का मोटर कति volt का हुन् थाहा भएपछि छानिन्छ।',warn:'अहिले नकिन्ने।'},
  mainsw:{nm:'मुख्य switch',st:12,buy:2,d:'20 A वा बढी थेग्ने चाहिन्छ। तपाईंसँग भएको कालो On/Off switch यसका लागि होइन।'},
  fuses:{nm:'Fuse box',st:12,buy:2,d:'मोटर, 5 V लाइन र TX2 लाई छुट्टाछुट्टै fuse चाहिन्छ।'},
  relay:{nm:'Relay',st:12,buy:2,d:'रातो button थिच्दा मोटरको बिजुली काट्छ।'},
  estop:{nm:'रातो button',st:12,buy:2,d:'थिच्दा मोटर तुरुन्त बन्द हुने emergency button।',warn:'रोबोट भुइँमा चलाउनुअघि यो हुनैपर्छ।'},
  conv5:{nm:'5 V 5 A converter',st:12,buy:2,d:'Hub, lidar र camera का लागि। LM2596 यति धेरैका लागि सानो छ।'},
  driver:{nm:'Motor driver',st:12,buy:2,d:'तय भएको छैन। मोटर हेरेपछि छानिन्छ।'},
  realmot:{nm:'असली मोटर',st:12,buy:2,d:'तय भएको छैन। पहिले 4-पाङ्ग्रे frame मा भएका मोटर जाँच्ने।'},
  camera:{nm:'नयाँ camera',st:12,buy:2,d:'तय भएको छैन। अहिले TX2 मा भएको सानो camera छ।'}
};

const STEPS = [
 {t:'पूरा रोबोट', lead:'औंलाले घुमाउनुहोस्, दुई औंलाले ठूलो बनाउनुहोस्। कुनै पार्ट वा तार थिच्नुभयो भने त्यो के हो र कति volt हो देखिन्छ।'},
 {t:'ESP32 एक्लै', lead:'पहिले ESP32 मात्र चलाएर हेर्ने। अरू कुनै पार्ट नजोड्ने।',
  before:['Laptop मा Arduino IDE राख्ने। Boards Manager मा “esp32 by Espressif Systems” (version 3 वा नयाँ) install गर्ने।','Project को sathi-esp32-tx2.zip खोलेर sathi_esp32.ino खोल्ने।'],
  test:['Board मा DOIT ESP32 DEVKIT V1 र सही port छानेर Upload थिच्ने। “Connecting...” मा अड्किए ESP32 को BOOT button थिचिराख्ने।','Serial Monitor मा 115200 baud र New Line राख्ने।','test लेखेर Enter, अनि go लेख्ने।'],
  ok:'ESP32 को नीलो बत्ती करिब 2 सेकेन्ड बल्छ र आफैं निभ्छ।', bad:'Port देखिएन भने अर्को USB cable लगाउने। कुनै cable ले charge मात्र गर्छ।'},
 {t:'बिजुलीका दुई छेउ', lead:'ESP32 मा GND pin दुईवटा मात्र छन्। त्यसैले breadboard ले सबैलाई बिजुली बाँड्छ।',
  danger:['3.3 V र 5 V का + लाइन एकअर्कासँग कहिल्यै नजोड्नुहोस्।'],
  before:['USB निकाल्ने।','Breadboard लाई ठाडो राख्ने: बायाँ छेउमा माथि 60, दायाँ छेउमा माथि 0 देखिने गरी। ESP32 लाई त्यसको माथि, USB port माथितिर र chip आफूतिर फर्काएर राख्ने।','टेप टाँसेर बायाँ छेउमा “3.3 V”, दायाँ छेउमा “5 V” लेख्ने।','छेउका लाइन बिचमा टुटेका छन्। चारैवटा तार माथिल्लो आधामा राख्ने।'],
  test:['चारैवटा तार फेरि मिलाउने, अनि USB लगाउने।','Multimeter छ भने बायाँ छेउमा करिब 3.3 V र दायाँ छेउमा करिब 5 V नाप्ने।'],
  ok:'ESP32 पहिले जस्तै चल्छ र कुनै तार तातो हुँदैन।'},
 {t:'Crash sensor, 2 वटा', lead:'रोबोटको अगाडिको bumper। ठोक्किँदा मोटर तुरुन्त बन्द हुन्छ।',
  danger:['ESP32 मा छापिएको TX2 भनेको pin 17 हो। यो Jetson TX2 कम्प्युटर होइन।'],
  before:['USB निकाल्ने।'],
  test:['USB लगाउने। config.h मा HAVE_BUMPER 1 बनाएर Upload गर्ने।','Serial Monitor मा test लेख्ने। दुवै sensor पालैपालो थिच्ने।'],
  ok:'थिच्दा bumper: PRESSED, छोड्दा bumper: free आउँछ।', bad:'उल्टो आए BUMPER_PRESSED लाई HIGH बनाउने।'},
 {t:'Infrared sensor, 4 वटा', lead:'यिनले भुइँ हेर्छन्। सिँढी वा टेबुलको छेउ आए रोबोट रोकिन्छ।',
  before:['USB निकाल्ने।','बायाँ र दायाँ भनेको रोबोटको आफ्नै हो, तपाईं त्यसको पछाडि उभिँदा जस्तो।'],
  test:['USB लगाउने। config.h मा HAVE_EDGES 1 बनाएर Upload गर्ने।','test लेख्ने। Sensor लाई टेबुलबाट 3 cm माथि राख्ने, अनि छेउबाट बाहिर लैजाने।','कालो भुइँमा पनि जाँच्ने।'],
  ok:'टेबुलमाथि floor, बाहिर NO FLOOR आउँछ।', bad:'नआए sensor को नीलो बाकसको स्क्रु बिस्तारै घुमाउने। उल्टो आए EDGE_NO_FLOOR लाई LOW बनाउने।'},
 {t:'Motion sensor', lead:'रोबोट घुमेको र ढल्किएको थाहा पाउँछ।',
  before:['USB निकाल्ने।','4 pin मात्र जोड्ने। XDA, XCL, AD0 र INT खाली राख्ने।'],
  test:['USB लगाउने। config.h मा HAVE_GYRO 1 बनाएर Upload गर्ने।','Sensor लाई टेबुलमा समतल राखेर test लेख्ने।'],
  ok:'pull: को तेस्रो अंक करिब 9.8 आउँछ।', bad:'gyro: NO ANSWER आए SDA र SCL साटिएको छ कि हेर्ने।'},
 {t:'Ultrasonic HC-SR04, 3 वटा', lead:'अगाडिको चिज कति टाढा छ नाप्छ।',
  danger:['Echo pin बाट 5 V आउँछ। सिधै ESP32 मा जोडे ESP32 बिग्रिन सक्छ। तीनवटा 1K resistor चाहिन्छ नै।'],
  need:'1K resistor 9 वटा (हरेक sensor लाई 3)। नकिनी यो चरण नगर्ने।',
  before:['USB निकाल्ने।','एउटै resistor का दुई खुट्टा एउटै छोटो लाइनमा नराख्ने।'],
  test:['USB लगाउनुअघि ESP32 तर्फको Echo तार निकालेर Ω मा नाप्ने: Echo देखि बिचको लाइन करिब 1000 Ω, बिचको लाइनदेखि GND करिब 2000 Ω।','नाप मिलेपछि Echo तार फेरि जोड्ने, अनि मात्र USB लगाउने। config.h मा HAVE_SONARS 1 बनाएर Upload गर्ने।','test लेख्ने, हात 20 cm अगाडि राख्ने।'],
  ok:'करिब 20 cm आउँछ।', bad:'NO ANSWER आए त्यही sensor को तार हेर्ने।'},
 {t:'Converter, 2 वटा', lead:'Converter ले 12 V लाई घटाउँछ। A लाई 5.0 V र B लाई 7.5 V मा मिलाउने।',
  danger:['Multimeter ले volt नमिलाई OUT मा कुनै पार्ट नजोड्नुहोस्। नयाँ converter मा जति पनि volt आउन सक्छ।','रातो barrel cable का दुवै तार राता छन्। यो चरणमा त्यो cable चाहिँदैन। रङ हेरेर + र − अनुमान नगर्नुहोस्।'],
  need:'Multimeter, screw भएको female barrel jack, र तार झाल्ने soldering iron।',
  before:['TX2 चलिरहेको भए menu बाट Shut down गरेर adapter निकाल्ने।','A र B भनेर टेपमा लेख्ने। OUT दुवैको खाली राख्ने।'],
  test:['Multimeter लाई DC volt मा राख्ने, अनि adapter लगाउने।','पहिले IN+ र IN− नाप्ने। +12 जति आउनुपर्छ। −12 आए तार उल्टो छ, तुरुन्त निकाल्ने।','अब OUT+ र OUT− नाप्दै पित्तलको सानो स्क्रु घुमाउने। धेरै फन्को लाग्न सक्छ।','A मा 5.0 V मिलाउने, अनि B मा 7.5 V। चित्रमा A नापेको देखाइएको छ।','मिलेपछि adapter निकाल्ने।'],
  ok:'Adapter फेरि लगाउँदा पनि उही volt आउँछ।', bad:'Converter A को 5 V लाई VIN वा breadboard को 5 V छेउमा नजोड्ने। त्यहाँ USB को 5 V पहिले नै छ।'},
 {t:'ढक्कनको servo र switch', lead:'Servo ले पार्सल बाकसको ढक्कन बन्द राख्छ। Switch ले ढक्कन बन्द छ कि भन्छ।',
  danger:['D12 मा दुई तारको खाली switch मात्र। Crash sensor बोर्ड जोडे ESP32 सुरु नै नहुन सक्छ।'],
  need:'Lid switch (3 खुट्टे सानो lever switch)। टेस्टका लागि D12 र GND बिच एउटा jumper तार राख्न सकिन्छ, तर असली रोबोटमा त्यो तार कहिल्यै नछोड्ने।',
  before:['USB र 12 V adapter दुवै निकाल्ने।','Converter A मा 5.0 V मिलिसकेको हुनुपर्छ।','Servo लाई ढक्कनमा नबाँध्ने, अचानक घुम्छ।'],
  test:['पहिले USB, अनि मात्र 12 V adapter लगाउने। config.h मा HAVE_BOX 1 बनाएर Upload गर्ने।','test, अनि open लेख्ने। Servo घुम्छ।','Switch छोडेर lock लेख्ने। NOT LOCKED नै रहनुपर्छ।','Switch थिच्ने। Servo फर्कन्छ।'],
  ok:'Switch थिचेपछि locked आउँछ।', bad:'Servo कराइरह्यो वा तात्यो भने बिजुली निकाल्ने।'},
 {t:'L298N र मोटर, टेस्ट मात्र', lead:'L298N र पहेँलो मोटर असली रोबोटका लागि कमजोर छन्। यो सिक्न र जाँच्न मात्र हो।',
  danger:['पाङ्ग्रा कतै नछोइने गरी गाडीलाई बाकसमाथि राख्नुहोस्।','पाङ्ग्रा अड्कियो भने तुरुन्त बिजुली काट्नुहोस्।'],
  need:'10K resistor 1 वटा।',
  before:['USB र 12 V adapter दुवै निकाल्ने।','पहिले मोटर एक्लै जाँच्ने: 4-cell pack का दुई तार एउटा मोटरमा, 2 सेकेन्ड मात्र।','अब pack हटाउने। ENA र ENB का jumper निकाल्ने, screw छेउको jumper राख्ने।','Converter B मा 7.5 V मिलिसकेको हुनुपर्छ।'],
  test:['पहिले USB, अनि मात्र 12 V adapter लगाउने। config.h मा MOTORS लाई MOTORS_TWO_PWM बनाएर Upload गर्ने।','test, अनि go लेख्ने।','फेरि go लेखेर crash sensor थिच्ने। पाङ्ग्रा तुरुन्त रोकिनुपर्छ।'],
  ok:'दुवै पाङ्ग्रा 2 सेकेन्ड अगाडि घुमेर रोकिन्छन्।', bad:'कराउने तर नघुम्ने भए MIN_POWER लाई 0.10 ले बढाउने, 0.40 सम्म मात्र। उल्टो घुमे LEFT_BACKWARDS वा RIGHT_BACKWARDS लाई true बनाउने। नघुमे motors: off पछाडिको कारण पढ्ने।'},
 {t:'Jetson TX2 र lidar', lead:'अब ठूलो कम्प्युटर। यसले USB बाट ESP32 लाई कता जाने भन्छ।',
  danger:['Adapter एउटै छ। TX2 मा लगाउँदा converter, servo र मोटरमा बिजुली हुँदैन।','पहिले menu बाट Shut down, अनि मात्र TX2 को बिजुली निकाल्नुहोस्।'],
  need:'आफ्नै बिजुली भएको USB hub। नआउन्जेल TX2 को USB मा एक पटकमा एउटा मात्र लगाउने। धर्के हरिया तार hub किनेपछिका हुन्।',
  before:['12 V adapter र laptop को USB निकाल्ने।','Lidar माथिको पारदर्शी film निकाल्ने।'],
  test:['ESP32 लाई TX2 को USB मा लगाएर terminal मा ls /dev/ttyUSB* लेख्ने। एउटा नाम आउँछ।','पहिलो पटक: sudo apt install python3-serial, अनि sudo usermod -aG dialout $USER लेखेर TX2 restart गर्ने।','tx2 folder भित्र python3 sathi_link.py चलाउने।'],
  ok:'motors: ok आउँछ। जोडिएका सबै sensor ठीक र ढक्कन lock भएको हुनुपर्छ।'},
 {t:'Encoder, 2 वटा', lead:'पछाडिका दुई पाङ्ग्रा कति घुमे गन्छ। Encoder अझै किनिएको छैन, त्यसैले यी signal तार पछिका लागि हुन्।',
  danger:['Encoder को बिजुली र GND तार यहाँ छैन, किनभने model तय भएको छैन। अनुमानले नजोड्नुहोस्।','A र B मा 5 V आउने encoder लाई सिधै ESP32 मा नजोड्नुहोस्। 10K resistor 3.3 V मा मात्र जान्छ।'],
  need:'Encoder 2 वटा र 10K resistor 4 वटा। किन्नुअघि model पक्का गर्ने।',
  before:['USB र 12 V adapter दुवै निकाल्ने।','ESP32 मा VP भनेको pin 36 र VN भनेको pin 39 हो।','Encoder पछाडिका असली पाङ्ग्रामा बस्छन्, पहेँलो टेस्ट मोटरमा होइन।'],
  test:['Encoder को बिजुली कसरी जोड्ने पक्का भएपछि मात्र यो टेस्ट गर्ने।','ESP32 को USB laptop मा लगाउने। config.h मा WHEEL_DIAMETER, WHEELS_APART र COUNTS_PER_TURN आफ्नो रोबोटको नाप अनुसार बदल्ने। अहिलेका अंक अनुमान हुन्।','HAVE_ENCODERS 1 बनाएर Upload गर्ने, अनि test लेख्ने।','हरेक पाङ्ग्रा हातले एक फन्को अगाडि घुमाउने।'],
  ok:'त्यो पाङ्ग्राको अंक करिब 0.82 m, वा पाङ्ग्राको व्यास गुणा 3.14 जति बढ्छ।', bad:'अंक घटे LEFT_ENCODER_BACKWARDS वा RIGHT_ENCODER_BACKWARDS लाई true बनाउने।'},
 {t:'पछि किन्ने र तय गर्ने', lead:'यी पार्ट अझै तय भएका वा किनिएका छैनन्। त्यसैले तार देखाइएको छैन। अहिले केही नजोड्नुहोस्।',
  danger:['Fuse र रातो button नजोडी रोबोट भुइँमा नचलाउनुहोस्।'],
  before:['पहिले 4-पाङ्ग्रे frame का मोटर कति volt का हुन् पत्ता लगाउने। त्यसपछि मात्र battery, driver र fuse छानिन्छ।'],
  skip:['Buzzer: transistor चाहिन्छ, प्रोग्राममा pin छैन।','GPS: घरभित्र काम गर्दैन।','microSD module र adapter: योजनामा छैन।','दोस्रो servo: जगेडा।','3 तारको servo cable: servo को तार छोटो भए मात्र।','कालो On/Off switch: कति ampere थेग्छ थाहा छैन।','रातो barrel cable: दुवै तार राता, नापेर मात्र।','Slotted disc: गन्ने sensor छैन।','थैलीको नीलो-कालो पार्ट र plate को कालो पार्ट: के हो पक्का छैन।']}
];
if (typeof module !== 'undefined') module.exports = {W, PARTS, STEPS, VOLT, ESP_LEFT, ESP_RIGHT};
