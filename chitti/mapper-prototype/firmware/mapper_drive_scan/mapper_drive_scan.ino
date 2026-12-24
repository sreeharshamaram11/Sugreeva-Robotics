// =====================================================================
//  Sugreeva Robotics · Mapper v1 · DRIVE + SONAR + BUMPERS + ENCODERS
//  Board: ESP32 Dev Module.   Library needed: "ESP32Servo" (Kevin Harrington)
//
//  Phone page:
//   - Hold an arrow = drive, let go = stop (stops by itself if WiFi drops)
//   - Sonar looks straight ahead while driving: stops if something is < 15 cm
//   - SCAN button: bot stops, sonar sweeps 0..180°, radar picture is drawn
//   - Bumpers (pins 32 / 4): hit while driving forward = stop + back off
//   - Encoders (pins 34 / 35): count wheel ticks, shown on the page with distance
// =====================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include "secrets.h"      // copy secrets_example.h to secrets.h and put your WiFi in it

// ---------------- settings you may change ----------------
#define WIFI_NAME  SECRET_WIFI_NAME
#define WIFI_PASS  SECRET_WIFI_PASS

// L298N (ENA/ENB caps removed)
#define ENA 25
#define IN1 26
#define IN2 27
#define IN3 14
#define IN4 13
#define ENB 33
// Bumpers: COM leg to GND, NO leg to pin
#define BUMP_L 32
#define BUMP_R 4
// Sonar + servo
#define TRIG_PIN  17      // printed "TX2" on some boards
#define ECHO_PIN  16      // printed "RX2", through the 1k/2k divider
#define SERVO_PIN 18
#define MIRROR    0       // 1 if the radar picture is left-right swapped
// Wheel encoders (LM393 D0 pins)
#define ENC_L 34
#define ENC_R 35
const float MM_PER_TICK = 3.14159 * 65.0 / 20.0;   // 65 mm wheel, 20-slot disc = ~10.2 mm per tick

const int  FRONT_STOP_CM  = 15;     // stop if something is closer than this ahead
const unsigned long CMD_TIMEOUT_MS = 400;
const unsigned long BACKOFF_MS     = 250;
const unsigned long WIFI_WAIT_MS   = 15000;
const int  STEP_DEG = 10;
const int  N_POINTS = 180 / STEP_DEG + 1;
const unsigned long SETTLE_MS = 120;
const int  MAX_CM = 300;

// ---------------- state ----------------
WebServer server(80);
Servo scanner;
int  speedPct = 70, trimPct = 0;
char currentCmd = 'S';
unsigned long lastCmdAt = 0, lastFrontAt = 0;
String lastStop = "none";
int  stopCount = 0;
bool stopLock = false;          // after a hit, forward stays blocked until the arrow is released
int  frontCm = -1;
int  distCm[N_POINTS];
unsigned long scanCount = 0;
bool scanning = false;
volatile long ticksL = 0, ticksR = 0;
volatile unsigned long lastTickL = 0, lastTickR = 0;

// Encoder interrupts: run instantly every time a slot passes the sensor.
// Noise filter: motor sparks make fake, very short pulses. A real tick must
// (a) still be HIGH when we look, and (b) come at least 8 ms after the last one.
// Real ticks at full speed are ~30 ms apart, so nothing real is lost.
const unsigned long MIN_TICK_US = 8000;
void IRAM_ATTR isrL() { unsigned long t = micros(); if (digitalRead(ENC_L) == HIGH && t - lastTickL > MIN_TICK_US) { ticksL++; lastTickL = t; } }
void IRAM_ATTR isrR() { unsigned long t = micros(); if (digitalRead(ENC_R) == HIGH && t - lastTickR > MIN_TICK_US) { ticksR++; lastTickR = t; } }

// ---------------- motors ----------------
void setMotor(int en, int inA, int inB, int pwm) {
  if (pwm > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
  else if (pwm < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); pwm = -pwm; }
  else              { digitalWrite(inA, LOW);  digitalWrite(inB, LOW); }
  analogWrite(en, constrain(pwm, 0, 255));
}
void drive(int l, int r) { setMotor(ENA, IN1, IN2, l); setMotor(ENB, IN3, IN4, r); }

bool hitLeft()  { return digitalRead(BUMP_L) == LOW; }
bool hitRight() { return digitalRead(BUMP_R) == LOW; }

void applyCmd(char c) {
  if (c != 'F') stopLock = false;
  if (c == 'F' && (stopLock || hitLeft() || hitRight())) c = 'S';
  if (scanning) c = 'S';
  int s = map(speedPct, 0, 100, 0, 255);
  int l = s * (100 + trimPct) / 100;
  int r = s * (100 - trimPct) / 100;
  int t = max(s * 7 / 10, 140);
  switch (c) {
    case 'F': drive( l,  r); break;
    case 'B': drive(-l, -r); break;
    case 'L': drive(-t,  t); break;
    case 'R': drive( t, -t); break;
    default:  drive( 0,  0); c = 'S';
  }
  if (c != currentCmd) { Serial.print("Drive: "); Serial.println(c); }
  currentCmd = c;
}

void emergencyStop(const char* why, bool backOff) {
  lastStop = why; stopCount++;
  Serial.print("STOP: "); Serial.println(why);
  if (backOff) {
    int s = map(speedPct, 0, 100, 0, 255);
    drive(-s, -s); delay(BACKOFF_MS);
  }
  applyCmd('S');
  stopLock = true;                     // set AFTER the stop, or the stop would clear it
}

// ---------------- sonar ----------------
int readOnceCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, 25000UL);
  if (us == 0) return -1;
  int cm = us / 58;
  if (cm < 2 || cm > MAX_CM) return -1;
  return cm;
}
int readMedianCm() {
  int v[3]; int k = 0;
  for (int i = 0; i < 3; i++) { int cm = readOnceCm(); if (cm > 0) v[k++] = cm; delay(30); }
  if (k == 0) return -1;
  for (int i = 0; i < k - 1; i++) for (int j = i + 1; j < k; j++) if (v[j] < v[i]) { int t = v[i]; v[i] = v[j]; v[j] = t; }
  return v[k / 2];
}
void scanOnce() {
  scanning = true;
  applyCmd('S');                                   // never scan while moving
  for (int i = 0; i < N_POINTS; i++) {
    scanner.write(i * STEP_DEG);
    delay(i == 0 ? 400 : SETTLE_MS);
    distCm[i] = readMedianCm();
  }
  scanner.write(90);
  delay(300);
  scanCount++;
  scanning = false;
  Serial.print("Scan "); Serial.print(scanCount); Serial.println(" done");
}

// checks straight ahead while driving forward
void checkFront() {
  if (scanning) return;
  unsigned long every = (currentCmd == 'F') ? 100 : 500;
  if (millis() - lastFrontAt < every) return;
  lastFrontAt = millis();
  frontCm = readOnceCm();
  if (currentCmd == 'F' && frontCm > 0 && frontCm < FRONT_STOP_CM) emergencyStop("SONAR (obstacle ahead)", false);
}
void checkBumpers() {
  if (currentCmd != 'F') return;
  bool l = hitLeft(), r = hitRight();
  if (!l && !r) return;
  emergencyStop((l && r) ? "BUMP BOTH" : (l ? "BUMP LEFT" : "BUMP RIGHT"), true);
}

// ---------------- phone page ----------------
const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Mapper</title>
<style>
 body{font-family:sans-serif;background:#eef3ea;margin:0;padding:12px;text-align:center;user-select:none;-webkit-user-select:none}
 h1{margin:4px 0;font-size:21px} #st{color:#555;margin:4px 0 10px}
 .pad{display:grid;grid-template-columns:repeat(3,84px);grid-template-rows:repeat(3,84px);gap:9px;justify-content:center}
 .pad button{font-size:32px;border:none;border-radius:16px;background:#5aa832;color:#fff;touch-action:none}
 .pad button.on{background:#2f6b14} #S{background:#c62828!important;font-size:19px!important}
 .row{margin:12px auto;max-width:340px;text-align:left} input[type=range]{width:100%}
 #info{margin:8px auto;max-width:340px;text-align:left;font-size:15px}
 canvas{width:100%;max-width:440px;background:#06100a;border-radius:12px;margin-top:6px}
 #scan{font-size:18px;padding:12px 22px;border:none;border-radius:12px;background:#1d4fa0;color:#fff;margin-top:8px}
</style></head><body>
<h1>Sugreeva Mapper</h1><div id="st">Hold an arrow to drive</div>
<div class="pad">
 <span></span><button id="F">&#9650;</button><span></span>
 <button id="L">&#9664;</button><button id="S">STOP</button><button id="R">&#9654;</button>
 <span></span><button id="B">&#9660;</button><span></span>
</div>
<div id="info">Ahead: <b id="fc">--</b> &nbsp;|&nbsp; Bumpers: <b id="bm">ok</b><br>Last stop: <b id="ls">none</b> (<span id="sc">0</span>)</div>
<div id="enc" style="margin:8px auto;max-width:340px;text-align:left;font-size:15px">Left ticks: <b id="tl">0</b> (<span id="dl">0</span> cm) &nbsp;|&nbsp; Right ticks: <b id="tr2">0</b> (<span id="dr">0</span> cm)<br><button id="zero" style="font-size:14px;padding:6px 12px;margin-top:6px">Reset ticks</button></div>
<div class="row">Speed: <b id="sv">70</b>%<input id="sp" type="range" min="30" max="100" value="70"></div>
<div class="row">Straightness trim: <b id="tv">0</b><input id="tr" type="range" min="-20" max="20" value="0"></div>
<button id="scan">SCAN (stops the bot)</button><br>
<canvas id="c" width="440" height="245"></canvas>
<script>
let timer=null,busy=false;
const st=document.getElementById('st');
function send(c){fetch('/cmd?c='+c).catch(()=>{});}
function start(c,el){stop();el.classList.add('on');send(c);timer=setInterval(()=>send(c),150);st.textContent='Driving';}
function stop(){if(timer){clearInterval(timer);timer=null;}document.querySelectorAll('.pad button').forEach(b=>b.classList.remove('on'));send('S');st.textContent='Stopped';}
['F','B','L','R'].forEach(c=>{const b=document.getElementById(c);
  b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);start(c,b);});
  ['pointerup','pointercancel','lostpointercapture'].forEach(ev=>b.addEventListener(ev,stop));});
document.getElementById('S').addEventListener('pointerdown',stop);
const sp=document.getElementById('sp'),tr=document.getElementById('tr');
sp.oninput=()=>{document.getElementById('sv').textContent=sp.value;fetch('/speed?v='+sp.value);};
tr.oninput=()=>{document.getElementById('tv').textContent=tr.value;fetch('/trim?v='+tr.value);};
fetch('/state').then(r=>r.json()).then(s=>{sp.value=s.speed;tr.value=s.trim;
  document.getElementById('sv').textContent=s.speed;document.getElementById('tv').textContent=s.trim;});
setInterval(()=>{if(busy)return;fetch('/state').then(r=>r.json()).then(s=>{
  document.getElementById('fc').textContent=s.front<0?'clear':s.front+' cm';
  document.getElementById('bm').textContent=(s.L?'LEFT ':'')+(s.R?'RIGHT ':'')||'ok';
  if(!s.L&&!s.R)document.getElementById('bm').textContent='ok';
  document.getElementById('tl').textContent=s.tL;document.getElementById('tr2').textContent=s.tR;
  document.getElementById('dl').textContent=(s.tL*s.mmTick/10).toFixed(1);document.getElementById('dr').textContent=(s.tR*s.mmTick/10).toFixed(1);
  document.getElementById('ls').textContent=s.stop;document.getElementById('sc').textContent=s.stops;}).catch(()=>{});},400);
document.getElementById('zero').onclick=()=>fetch('/zero');
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
// radar
const c=document.getElementById('c'),g=c.getContext('2d');
function draw(j){const W=c.width,H=c.height,cx=W/2,cy=H-10,R=Math.min(cx,cy)-10,range=200;
  g.clearRect(0,0,W,H);g.strokeStyle='#1f5a36';g.fillStyle='#4f8f68';g.font='11px sans-serif';
  for(let m=50;m<=range;m+=50){g.beginPath();g.arc(cx,cy,R*m/range,Math.PI,2*Math.PI);g.stroke();g.fillText((m/100)+'m',cx+R*m/range-12,cy-2);}
  const pts=[];j.d.forEach((cm,i)=>{let a=i*j.step;if(j.mirror)a=180-a;const r=a*Math.PI/180;
    if(cm<0||cm>range){pts.push(null);return;}const rr=R*cm/range;pts.push([cx+rr*Math.cos(r),cy-rr*Math.sin(r)]);});
  g.strokeStyle='#ffb000';g.lineWidth=2;g.beginPath();let pen=false;
  pts.forEach(p=>{if(!p){pen=false;return;}if(!pen){g.moveTo(p[0],p[1]);pen=true;}else g.lineTo(p[0],p[1]);});g.stroke();g.lineWidth=1;
  g.fillStyle='#ff4d4d';pts.forEach(p=>{if(p){g.beginPath();g.arc(p[0],p[1],4,0,7);g.fill();}});
  g.fillStyle='#2e8b57';g.beginPath();g.arc(cx,cy,7,0,7);g.fill();g.fillStyle='#8fc9a3';g.fillText('FRONT',cx-16,12);}
document.getElementById('scan').onclick=async()=>{if(busy)return;busy=true;stop();st.textContent='Scanning... (4 s)';
  try{const r=await fetch('/scan');draw(await r.json());st.textContent='Scan done';}catch(e){st.textContent='No reply';}busy=false;};
fetch('/data').then(r=>r.json()).then(j=>{if(j.n>0)draw(j);}).catch(()=>{});
</script></body></html>
)rawliteral";

void sendScan() {
  String j = "{\"step\":"; j += STEP_DEG; j += ",\"mirror\":"; j += MIRROR;
  j += ",\"n\":"; j += scanCount; j += ",\"d\":[";
  for (int i = 0; i < N_POINTS; i++) { if (i) j += ","; j += distCm[i]; }
  j += "]}";
  server.send(200, "application/json", j);
}
void handleRoot() { server.send_P(200, "text/html", PAGE); }
void handleCmd() {
  String c = server.arg("c");
  lastCmdAt = millis();
  applyCmd(c.length() ? c[0] : 'S');
  server.send(200, "text/plain", "ok");
}
void handleSpeed() { speedPct = constrain(server.arg("v").toInt(), 0, 100); server.send(200, "text/plain", "ok"); }
void handleTrim()  { trimPct  = constrain(server.arg("v").toInt(), -20, 20); server.send(200, "text/plain", "ok"); }
void handleState() {
  String j = "{\"speed\":"; j += speedPct; j += ",\"trim\":"; j += trimPct;
  j += ",\"front\":"; j += frontCm;
  j += ",\"L\":"; j += hitLeft() ? 1 : 0; j += ",\"R\":"; j += hitRight() ? 1 : 0;
  j += ",\"tL\":"; j += ticksL; j += ",\"tR\":"; j += ticksR;
  j += ",\"mmTick\":"; j += String(MM_PER_TICK, 2);
  j += ",\"stop\":\""; j += lastStop; j += "\",\"stops\":"; j += stopCount; j += "}";
  server.send(200, "application/json", j);
}
void handleScan() { scanOnce(); sendScan(); }

// ---------------- WiFi ----------------
void startWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_NAME, WIFI_PASS);
  Serial.print("Connecting to WiFi");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_WAIT_MS) { delay(500); Serial.print("."); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) { Serial.print("Open on your phone:  http://"); Serial.println(WiFi.localIP()); }
  else {
    WiFi.mode(WIFI_AP); WiFi.softAP("Sugreeva-Mapper", "12345678");
    Serial.println("Home WiFi not found. Join 'Sugreeva-Mapper' (12345678), open http://192.168.4.1");
  }
}

void setup() {
  int pins[] = {ENA, IN1, IN2, IN3, IN4, ENB};
  for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }   // motors OFF first
  pinMode(BUMP_L, INPUT_PULLUP);
  pinMode(BUMP_R, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT); digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  for (int i = 0; i < N_POINTS; i++) distCm[i] = -1;
  pinMode(ENC_L, INPUT);                   // 34/35 have no internal pull-up; the LM393 board has its own
  pinMode(ENC_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, RISING);

  Serial.begin(115200);
  delay(200);
  Serial.println("\nSugreeva Mapper - drive + sonar");

  scanner.setPeriodHertz(50);
  scanner.attach(SERVO_PIN, 500, 2400);
  scanner.write(90);                       // look straight ahead

  startWiFi();
  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/speed", handleSpeed);
  server.on("/trim", handleTrim);
  server.on("/state", handleState);
  server.on("/scan", handleScan);
  server.on("/data", [](){ sendScan(); });
  server.on("/zero", [](){ ticksL = 0; ticksR = 0; server.send(200, "text/plain", "ok"); });
  server.begin();
}

void loop() {
  server.handleClient();
  checkBumpers();
  checkFront();
  if (currentCmd != 'S' && millis() - lastCmdAt > CMD_TIMEOUT_MS) {   // phone went quiet
    applyCmd('S');
    Serial.println("No command from phone - stopped");
  }
}
