/*
  chitti_suction_10pct_2min.ino  -  Chitti V6, blower only, 10 % for 2 minutes (4 Dec 2026, v3: phone control)
  Board: DOIT ESP32 DEVKIT V1.

  CONTROL FROM YOUR PHONE (no laptop needed):
    1. Rocker ON (battery only). The ESC plays its power-up tune.
    2. Phone WiFi -> join "Chitti" (password chitti123)  ->  open http://192.168.4.1
       (Chitti makes its own WiFi only; it does not join the home WiFi in this test.)
    3. Press START. The page shows a live log, like the Serial Monitor.
  The laptop Serial Monitor still works too (115200, Newline): same keys as the buttons.

  What it does:
    1. Holds every other motor OFF (wheels, side brushes) and centres the servo, so nothing else moves.
    2. Keeps the ESC signal wire LOW (no pulses) until START. Reason: pulses arriving before the ESC has
       battery power can half-power the ESC through its signal wire, and then it never starts (no beeps).
    3. On START: 0 % for 3 s so the ESC arms (beeps), ramps to 10 % over 2 s, holds, ramps down,
       stops at exactly 2 minutes.
    4. Logs time, throttle and battery voltage every second.
  Keys / buttons:  s START   x STOP   1..5 = 10..50 %   r restart the ESP32 (same as EN)
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

const char* AP_NAME = "Chitti";                       // Chitti's own WiFi, always on
const char* AP_PASS = "chitti123";

const int PIN_ESC = 16;                              // ESC orange signal wire (RX2)
const int PIN_SERVO = 19;
const int PIN_BATT = 32;                             // 10k / 2k divider, volts x 6
const int OFF_PINS[] = {25, 26, 27, 33, 14, 13, 12, 15};   // wheel driver, brush driver, sonar trigger

const int US_MIN = 1000, US_MAX = 2000;              // 0 % and 100 % pulse widths
const unsigned long ARM_MS = 3000;                   // 0 % for 3 s after START, so the ESC arms
const unsigned long RUN_MS = 120000UL;               // whole run, ramps included
const unsigned long RAMP_DOWN_MS = 2000;             // ramp-down starts 2 s before the end
const int STEP_US = 1;                               // 1 us per 20 ms = 100 us (10 %) in 2 s

int targetPct = 10;
int nowUs = US_MIN;
bool running = false;
bool escOn = false;                                  // false = signal wire held LOW, no pulses
unsigned long runStart = 0, lastTick = 0, lastPrint = 0, lastHint = 0;
WebServer server(80);

// ---------- log: goes to the Serial Monitor AND the phone page (last 40 lines kept) ----------
const int LOG_N = 40;
String logLines[LOG_N];
int logHead = 0, logCount = 0;
void logf(const char* fmt, ...) {
  char buf[160];
  va_list a; va_start(a, fmt); vsnprintf(buf, sizeof(buf), fmt, a); va_end(a);
  Serial.println(buf);
  char t[12]; snprintf(t, sizeof(t), "%5lu  ", millis() / 1000);
  logLines[logHead] = String(t) + buf;
  logHead = (logHead + 1) % LOG_N; if (logCount < LOG_N) logCount++;
}

// ---------- PWM ----------
void pwmSetup(int pin, int ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, 50, 16);
#else
  ledcSetup(ch, 50, 16); ledcAttachPin(pin, ch);
#endif
}
void writeUs(int pin, int ch, int us) {
  uint32_t duty = (uint32_t)((uint64_t)us * 65535UL / 20000UL);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}
float battery() { return analogReadMilliVolts(PIN_BATT) * 6.0 / 1000.0; }
int pctToUs(int p) { return US_MIN + (US_MAX - US_MIN) * p / 100; }
long runMs() { return (long)(millis() - runStart); }   // negative while the ESC is still arming

// ---------- actions ----------
void startRun() {
  if (running) { logf("already running"); return; }
  if (!escOn) {                                      // first start: begin pulses at 0 % and let the ESC arm
    pwmSetup(PIN_ESC, 0); writeUs(PIN_ESC, 0, US_MIN); escOn = true;
    runStart = millis() + ARM_MS;
    logf("Signal ON at 0 %% - ESC arming for 3 s, listen for the beeps...");
  } else runStart = millis();
  running = true;
  logf("START: %d %% for 2 min", targetPct);
}
void stopNow(const char* why) {
  running = false; nowUs = US_MIN;
  if (escOn) writeUs(PIN_ESC, 0, nowUs);
  logf("STOP (%s)", why);
}
void command(char c) {
  if (c == 'x' || c == 'X') stopNow("stop pressed");
  else if (c == 's' || c == 'S') startRun();
  else if (c == 'r' || c == 'R') { stopNow("restart"); logf("Restarting..."); delay(300); ESP.restart(); }
  else if (c >= '1' && c <= '5') { targetPct = (c - '0') * 10; logf("target now %d %%", targetPct); }
}

// ---------- phone page ----------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Chitti suction</title><style>body{font-family:sans-serif;margin:8px;text-align:center}
button{font-size:20px;margin:4px;padding:14px 18px;border:0;border-radius:10px;background:#1f5fa8;color:#fff}
.g{background:#2a2}.r{background:#d22;font-size:26px;padding:18px 40px}
#st{font-size:17px;margin:8px}#log{text-align:left;background:#111;color:#0f0;font:13px monospace;padding:8px;height:45vh;overflow-y:auto;white-space:pre-wrap}</style></head><body>
<h2>Chitti suction test</h2><div id='st'>...</div>
<button class='g' onclick="c('s')">START</button><button class='r' onclick="c('x')">STOP</button><br>
<button onclick="c('1')">10%</button><button onclick="c('2')">20%</button><button onclick="c('3')">30%</button><button onclick="c('4')">40%</button><button onclick="c('5')">50%</button><br>
<button onclick="if(confirm('Restart the ESP32?'))c('r')">restart ESP32</button>
<div id='log'></div>
<script>
function c(k){fetch('/cmd?c='+k)}
function u(){fetch('/state').then(r=>r.json()).then(d=>{
document.getElementById('st').innerHTML=(d.run?'<b style=color:#2a2>RUNNING</b>':'<b>STOPPED</b>')+' | blower <b>'+d.pct+' %</b> (target '+d.tgt+' %) | battery <b>'+d.bat+' V</b>'+(d.ip?'<br>home WiFi address: '+d.ip:'');
var L=document.getElementById('log');var end=L.scrollTop+L.clientHeight>=L.scrollHeight-5;L.textContent=d.log;if(end)L.scrollTop=L.scrollHeight;});}
setInterval(u,1000);u();
</script></body></html>)HTML";

void handleRoot() { server.send_P(200, "text/html", PAGE); }
void handleCmd() { if (server.hasArg("c") && server.arg("c").length()) command(server.arg("c")[0]); server.send(200, "text/plain", "ok"); }
String jsonEsc(const String& s) {
  String o; o.reserve(s.length() + 8);
  for (unsigned i = 0; i < s.length(); i++) { char ch = s[i]; if (ch == '"' || ch == '\\') o += '\\'; if (ch == '\n') { o += "\\n"; continue; } o += ch; }
  return o;
}
void handleState() {
  String lg;
  for (int i = 0; i < logCount; i++) { lg += logLines[(logHead - logCount + i + LOG_N) % LOG_N]; lg += '\n'; }
  String ip = "";
  String j = "{\"run\":" + String(running ? "true" : "false") + ",\"pct\":" + String((nowUs - US_MIN) / 10) +
             ",\"tgt\":" + String(targetPct) + ",\"bat\":" + String(battery(), 2) + ",\"ip\":\"" + ip + "\",\"log\":\"" + jsonEsc(lg) + "\"}";
  server.send(200, "application/json", j);
}

void setup() {
  for (int p : OFF_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }   // nothing else can move
  pinMode(PIN_ESC, OUTPUT); digitalWrite(PIN_ESC, LOW);                 // NO pulses until START
  pwmSetup(PIN_SERVO, 1); writeUs(PIN_SERVO, 1, 1500);                  // servo centred, still
  Serial.begin(115200); Serial.setTimeout(50);
  analogSetAttenuation(ADC_11db);
  delay(300);
  logf("=== Chitti suction test: 10 %% for 2 min ===");
  logf("Battery %.2f V. ESC signal OFF until START.", battery());

  // Chitti's OWN WiFi only (no home WiFi): trying to join a router at the same time makes the ESP32
  // hop channels while it searches, and phones then often can't see or join the Chitti network.
  WiFi.persistent(false);
  WiFi.disconnect(true);                             // forget any old home-WiFi connection attempt
  WiFi.mode(WIFI_AP);
  delay(100);
  bool apOk = WiFi.softAP(AP_NAME, AP_PASS, 6);      // channel 6
  WiFi.setTxPower(WIFI_POWER_8_5dBm);                // lower radio power: less current spike, plenty for one room
  logf("Chitti WiFi %s. Phone: join '%s' (password %s), open http://%s",
       apOk ? "ON" : "FAILED", AP_NAME, AP_PASS, WiFi.softAPIP().toString().c_str());
  server.on("/", handleRoot); server.on("/cmd", handleCmd); server.on("/state", handleState);
  server.begin();
  logf("Keys: s START, x STOP, 1..5 = 10..50 %%, r restart");
}

void loop() {
  server.handleClient();
  while (Serial.available()) command(Serial.read());
  if (!running && millis() - lastHint >= 10000) {     // reminder every 10 s while waiting
    lastHint = millis();
    logf("Waiting. Battery %.2f V. Rocker ON, then START (%d %% for 2 min).", battery(), targetPct);
  }
  if (running && runMs() >= (long)RUN_MS) { running = false; logf("DONE: 2 minutes finished. START to run again."); }

  if (millis() - lastTick >= 20) {                    // ramp 1 us every 20 ms, never jump
    lastTick = millis();
    long e = runMs();
    int want = (running && e >= 0 && e < (long)(RUN_MS - RAMP_DOWN_MS)) ? pctToUs(targetPct) : US_MIN;
    if (nowUs < want) nowUs = min(nowUs + STEP_US, want);
    else if (nowUs > want) nowUs = max(nowUs - STEP_US, want);
    if (escOn) writeUs(PIN_ESC, 0, nowUs);
  }
  if (running && runMs() >= 0 && millis() - lastPrint >= 1000) {
    lastPrint = millis();
    logf("t=%3ld s | blower %d %% (%d us) | battery %.2f V", runMs() / 1000, (nowUs - US_MIN) / 10, nowUs, battery());
  }
}
