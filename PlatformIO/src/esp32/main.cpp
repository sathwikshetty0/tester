#include <Arduino.h>
/* ===== ESP32 – WEB DASHBOARD (AP)  (v2: + Nano MCU test) =====
 Wi-Fi "Sensor-Tester" / 12345678 -> http://192.168.4.1
 GPIO16 RX2 <- Mega TX2 16 (1k/2k divider), GPIO17 TX2 -> Mega RX2 17, GND common */
#include <WiFi.h>
#include <WebServer.h>

const char* AP_SSID = "Sensor-Tester";
const char* AP_PASS = "12345678";
#define MEGA_RX 16
#define MEGA_TX 17
HardwareSerial Mega(2);
WebServer server(80);

const int NUM = 11;
const char* NAMES[NUM] = {"MQ-2 Gas","IR Obstacle","PIR Motion","Rain","Soil Moist",
                          "Sound","DHT11","HC-SR04","Servo","BMP280","HC-05 BT"};
int8_t res[NUM]; String det[NUM];
#define MAXA 16
String aName[MAXA], aWire[MAXA], aDet[MAXA]; int8_t aRes[MAXA]; int aCount = 0;
int8_t mRes = -1; String mDet = "", mInfo = "";          // Nano MCU test
String askMsg = "";                                       // YES/NO question from the Mega
String liveCsv = "", statusMsg = "Waiting for Mega...", line;
bool running = false; unsigned long lastRx = 0;

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Sensor Tester</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:10px}
h2,h3{margin:8px 0}.bar{display:flex;gap:8px;margin:10px 0}
button{padding:10px 14px;border:0;border-radius:6px;font-weight:bold;color:#fff}
.all{background:#2e7d32;flex:1}.ab{background:#c62828}.t{background:#1565c0;padding:6px 10px}
.mc{background:#6a1b9a;width:100%;padding:12px}
table{width:100%;border-collapse:collapse}td,th{padding:8px 4px;border-bottom:1px solid #333;font-size:14px;text-align:left}
.P{color:#4caf50;font-weight:bold}.F{color:#f44336;font-weight:bold}.N{color:#888}
#msg{background:#222;padding:8px;border-radius:6px;min-height:20px}
.on{color:#4caf50}.off{color:#f44336}small{color:#999;font-size:11px}
.box{background:#1b1b1b;border:1px solid #333;border-radius:8px;padding:10px;margin-top:14px}
select{width:100%;padding:8px;font-size:15px}.w{font-family:monospace;background:#000;padding:8px;margin:8px 0;border-radius:6px;color:#8fd}
</style></head><body>
<h2>Sensor Tester</h2>
<div>Mega link: <b id="link" class="off">offline</b> &nbsp; <span id="run"></span></div>
<div id="msg">-</div>
<div id="askb" class="box" style="display:none;border-color:#ffb300;background:#2a2200">
<b id="askq" style="font-size:17px"></b><br><small>Watch the Nano's D13 LED for 10 s, then answer.</small><br><br>
<div class="bar"><button class="all" onclick="ans(1)">YES</button><button class="ab" style="flex:1" onclick="ans(0)">NO</button></div></div>
<div class="bar"><button class="all" onclick="c('A')">TEST ALL</button><button class="ab" onclick="c('X')">ABORT</button></div>
<table><thead><tr><th>Sensor</th><th>Live</th><th>Result</th><th></th></tr></thead><tbody id="tb"></tbody></table>
<div class="box"><h3>Add-on sensor</h3>
<select id="as" onchange="sw()"></select>
<div class="w" id="aw">Loading list...</div>
<label><input type="checkbox" id="ok"> I connected it exactly as shown</label><br><br>
<button class="t" onclick="ta()">TEST ADD-ON</button>
<p>Result: <b id="ar" class="N">--</b> <small id="ad"></small></p></div>
<div class="box"><h3>Microcontroller test: Arduino Nano</h3>
<div class="w">Nano RST -&gt; Mega D22<br>Nano D11 -&gt; Mega D24 (MOSI)<br>Nano D12 -&gt; Mega D27 (MISO)<br>Nano D13 -&gt; Mega D28 (SCK)<br>Nano D0 RX -&gt; Mega TX3 D14<br>Nano D1 TX -&gt; Mega RX3 D15<br>Nano 5V -&gt; 5V, GND -&gt; GND</div>
<small>Mega flashes a UART test program over ISP (bootloader kept, Nano sketch + EEPROM erased), <b>Test 1:</b> D13 LED blinks 5&nbsp;s ON / 5&nbsp;s OFF, you answer YES/NO. <b>Test 2:</b> RX/TX echo of 16 bytes.</small><br><br>
<label><input type="checkbox" id="mok"> Nano wired as shown</label><br><br>
<button class="mc" onclick="tm()">TEST NANO (ISP flash + UART)</button><br><br>
<button class="t" style="width:100%;padding:10px" onclick="tb()">TEST 1 ONLY: LED BLINK (5 s ON / 5 s OFF)</button>
<p>Result: <b id="mr" class="N">--</b> <small id="md"></small><br><small id="mi"></small></p></div>
<script>
const N=["MQ-2 Gas","IR Obstacle","PIR Motion","Rain","Soil Moist","Sound","DHT11","HC-SR04","Servo","BMP280","HC-05 BT"];
const $=i=>document.getElementById(i);
let h='';N.forEach((n,i)=>{h+=`<tr><td>${n}<br><small id="d${i}"></small></td><td id="l${i}">-</td><td id="r${i}" class="N">--</td><td><button class="t" onclick="c('T,${i}')">Test</button></td></tr>`});
$('tb').innerHTML=h;
function c(x){fetch('/cmd?c='+encodeURIComponent(x))}
function v(x,s){return x<=-999?'ERR':x+s}
function hl(x){return x?'HIGH':'LOW'}
function mark(e,r){e.textContent=r==1?'PASS':r==0?'FAIL':'--';e.className=r==1?'P':r==0?'F':'N';}
function live(i,L){switch(i){
case 0:return 'A:'+L[0]+' D:'+hl(L[1]);case 1:return hl(L[2])+(L[2]?'':' (object)');
case 2:return L[3]?'MOTION':'none';case 3:return 'A:'+L[4]+' D:'+hl(L[5]);
case 4:return L[6];case 5:return hl(L[7]);case 6:return v(L[9],'°C ')+v(L[10],'%');
case 7:return v(L[8],' cm');case 9:return v(L[11],'°C ')+v(L[12],' hPa');default:return '-';}}
let A={n:[],w:[]};
async function la(){try{A=await (await fetch('/addons')).json();
 if(A.n.length){$('as').innerHTML=A.n.map((n,i)=>`<option value="${i}">${i}: ${n}</option>`).join('');sw();}}catch(e){}
 if(!A.n.length)setTimeout(la,2000);}
function sw(){const i=+$('as').value||0;$('aw').innerHTML=(A.w[i]||'').split('|').join('<br>');$('ok').checked=false;}
function ta(){if(!A.n.length)return;if(!$('ok').checked){alert('Connect the module as shown, then tick the box');return;}c('C,'+$('as').value);}
function tm(){if(!$('mok').checked){alert('Wire the Nano as shown, then tick the box');return;}
 if(!confirm('The Nano\'s current sketch and EEPROM will be erased. Continue?'))return;
 $('mr').textContent='...';$('mr').className='N';$('md').textContent='';c('M');}
function ans(v){$('askb').style.display='none';c('K,'+v);}
function tb(){if(!$('mok').checked){alert('Wire the Nano as shown, then tick the box');return;}
 if(!confirm('The Nano\'s current sketch will be replaced by the LED test. Continue?'))return;
 $('mr').textContent='...';$('mr').className='N';$('md').textContent='';c('B');}
async function poll(){
 try{const j=await (await fetch('/status')).json();
  $('link').textContent=j.online?'online':'offline';$('link').className=j.online?'on':'off';
  $('run').textContent=j.running?'⏳ testing...':'';$('msg').textContent=j.msg;
  if(j.live.length>=13)for(let i=0;i<N.length;i++)$('l'+i).textContent=live(i,j.live);
  for(let i=0;i<N.length;i++){mark($('r'+i),j.res[i]);$('d'+i).textContent=j.det[i];}
  const k=+$('as').value||0;mark($('ar'),j.ar[k]);$('ad').textContent=j.ad[k]||'';
  if(!(j.running&&j.mr<0&&$('mr').textContent=='...'))mark($('mr'),j.mr);
  $('md').textContent=j.md;$('mi').textContent=j.mi;
  if(j.ask){$('askq').textContent=j.ask;$('askb').style.display='block';}else $('askb').style.display='none';
 }catch(e){}
 setTimeout(poll,700);}
la();poll();
</script></body></html>
)rawliteral";

String jsonSafe(String s) { s.replace("\\", "/"); s.replace("\"", "'"); return s; }
bool validCsv(const String& s) {
  for (unsigned i = 0; i < s.length(); i++) { char ch = s[i]; if (!(isdigit(ch) || ch == '-' || ch == '.' || ch == ',')) return false; }
  return s.length() > 0;
}

void parseLine(const String& s) {
  lastRx = millis();
  char t = s.charAt(0);
  if (t == 'L' && s.length() > 2) { String c = s.substring(2); if (validCsv(c)) liveCsv = c; }
  else if (t == 'S') { running = true; statusMsg = s.substring(2); }
  else if (t == 'R' || t == 'Y') {
    int a = s.indexOf(',', 2), b = s.indexOf(',', a + 1);
    if (a > 0) {
      int id = s.substring(2, a).toInt(); char r = s.charAt(a + 1);
      int8_t rv = (r == 'P') ? 1 : (r == 'F' ? 0 : -1);
      String d = (b > 0) ? s.substring(b + 1) : "";
      String rs = (r == 'P' ? " PASS" : r == 'F' ? " FAIL" : " STOPPED");
      if (t == 'R' && id >= 0 && id < NUM) { res[id] = rv; det[id] = d; statusMsg = String(NAMES[id]) + rs; }
      if (t == 'Y' && id >= 0 && id < MAXA) { aRes[id] = rv; aDet[id] = d; statusMsg = "Add-on " + aName[id] + rs; }
    }
  }
  else if (t == 'U' && s.length() > 2) {                 // U,P|F|S,detail  (Nano MCU result)
    char r = s.charAt(2);
    mRes = (r == 'P') ? 1 : (r == 'F' ? 0 : -1);
    mDet = s.length() > 4 ? s.substring(4) : "";
    statusMsg = String("Nano MCU test") + (r == 'P' ? " PASS" : r == 'F' ? " FAIL" : " STOPPED");
  }
  else if (t == 'V' && s.length() > 2) mInfo = s.substring(2);   // chip / fuse info
  else if (t == 'K') askMsg = s.length() > 2 ? s.substring(2) : "";  // question for the user (empty = clear)
  else if (t == 'N') {
    int a = s.indexOf(',', 2), b = s.indexOf(';');
    if (a > 0 && b > a) {
      int id = s.substring(2, a).toInt();
      if (id >= 0 && id < MAXA) { aName[id] = s.substring(a + 1, b); aWire[id] = s.substring(b + 1); if (id + 1 > aCount) aCount = id + 1; }
    }
  }
  else if (t == 'D') statusMsg = "Test-all finished: " + s.substring(2);
  else if (t == 'I') running = false;
  else if (t == 'H') { statusMsg = "Mega ready"; if (!aCount) Mega.println("Q"); }
  Serial.println(s);
}

void readMega() {
  while (Mega.available()) {
    char c = Mega.read();
    if (c == '\n') { line.trim(); if (line.length()) parseLine(line); line = ""; }
    else if (c != '\r' && line.length() < 250) line += c;
  }
}

void handleStatus() {
  String j = "{\"online\":"; j += (millis() - lastRx < 5000) ? "true" : "false";
  j += ",\"running\":"; j += running ? "true" : "false";
  j += ",\"msg\":\"" + jsonSafe(statusMsg) + "\",\"live\":[" + liveCsv + "],\"res\":[";
  for (int i = 0; i < NUM; i++) { j += res[i]; if (i < NUM - 1) j += ','; }
  j += "],\"det\":[";
  for (int i = 0; i < NUM; i++) { j += "\"" + jsonSafe(det[i]) + "\""; if (i < NUM - 1) j += ','; }
  j += "],\"ar\":[";
  for (int i = 0; i < MAXA; i++) { j += aRes[i]; if (i < MAXA - 1) j += ','; }
  j += "],\"ad\":[";
  for (int i = 0; i < MAXA; i++) { j += "\"" + jsonSafe(aDet[i]) + "\""; if (i < MAXA - 1) j += ','; }
  j += "],\"mr\":"; j += mRes;
  j += ",\"md\":\"" + jsonSafe(mDet) + "\",\"mi\":\"" + jsonSafe(mInfo) + "\",\"ask\":\"" + jsonSafe(askMsg) + "\"}";
  server.send(200, "application/json", j);
}

void handleAddons() {
  if (!aCount) Mega.println("Q");
  String j = "{\"n\":[";
  for (int i = 0; i < aCount; i++) { j += "\"" + jsonSafe(aName[i]) + "\""; if (i < aCount - 1) j += ','; }
  j += "],\"w\":[";
  for (int i = 0; i < aCount; i++) { j += "\"" + jsonSafe(aWire[i]) + "\""; if (i < aCount - 1) j += ','; }
  j += "]}";
  server.send(200, "application/json", j);
}

void handleCmd() {
  String c = server.arg("c");
  if (c == "K,1" || c == "K,0") { Mega.println(c); askMsg = ""; server.send(200, "text/plain", "OK"); return; }
  if (c == "A" || c == "X" || c == "M" || c == "B" || c.startsWith("T,") || c.startsWith("C,")) {
    Mega.println(c);
    if (c == "A") for (int i = 0; i < NUM; i++) { res[i] = -1; det[i] = ""; }
    if (c == "M" || c == "B") { mRes = -1; mDet = ""; mInfo = ""; running = true; statusMsg = c == "M" ? "Nano test started (Test 1 LED, Test 2 UART)..." : "Nano Test 1: loading LED blink..."; }
    server.send(200, "text/plain", "OK");
  } else server.send(400, "text/plain", "Bad cmd");
}

void setup() {
  Serial.begin(115200);
  Mega.begin(57600, SERIAL_8N1, MEGA_RX, MEGA_TX);
  for (int i = 0; i < NUM; i++) { res[i] = -1; det[i] = ""; }
  for (int i = 0; i < MAXA; i++) { aRes[i] = -1; aDet[i] = ""; }
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());
  server.on("/", [] { server.send_P(200, "text/html", PAGE); });
  server.on("/status", handleStatus);
  server.on("/addons", handleAddons);
  server.on("/cmd", handleCmd);
  server.begin();
  delay(500);
  Mega.println("P");
  Mega.println("Q");   // ask Mega for add-on list
}

void loop() { server.handleClient(); readMega(); }
