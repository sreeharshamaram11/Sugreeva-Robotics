// =====================================================================
//  Sugreeva Robotics · Garden Mister v2  (24 Dec 2026)
//  Board: ESP8266 NodeMCU  (Arduino IDE: Tools > Board > "NodeMCU 1.0 (ESP-12E Module)")
//
//  A 12 V pump sprays mist through 20 fogger nozzles. The ESP8266 switches it with a relay.
//
//  The pump can be switched 3 ways:
//    1. Phone  - open the IP address shown in Serial Monitor, tap ON / OFF
//    2. Button - press once = ON, press again = OFF (optional, D2 to GND)
//    3. Serial - type  on  or  off  in Serial Monitor (115200 baud, "Newline")
//  However it was turned on, it switches itself OFF after MAX_RUN_MS.
//
//  NEW in v2 - WATER-LEVEL PROTECTION (the pump must never run dry):
//    An ultrasonic sensor (HC-SR04) sits on the tank lid looking down at the water.
//    - Water below the minimum depth for 2 s   -> pump OFF and locked ("tank low")
//    - Locked until the water is back 3 cm above that minimum for 3 s (no on/off chatter)
//    - Sensor gives no good reading for 3 s     -> pump OFF and locked ("sensor fault")
//      (a broken sensor must never let the pump run dry)
//    - Tank size and minimum are set by typed commands and saved (kept after power off)
//    - The phone page shows the water level, refreshed every 3 s
//
//  Serial / phone-terminal commands:  on | off | level | tank <cm> | empty | full | min <cm>
//                                     sensor on | sensor off | help
// =====================================================================

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <EEPROM.h>
#include "secrets.h"              // your WiFi name + password (copy secrets_example.h to secrets.h)

// ---------------- WiFi ----------------
#define WIFI_NAME   SECRET_WIFI_NAME
#define WIFI_PASS   SECRET_WIFI_PASS

// ---------------- pins ----------------
#define RELAY_PIN   D1            // relay S (signal) pin
#define BUTTON_PIN  D2            // optional push button, other leg to GND (not fitted in the v7 box)
#define TRIG_PIN    D5            // water-level sensor TRIG
#define ECHO_PIN    D6            // water-level sensor ECHO, through the 1k / 2k divider (5 V -> 3.3 V)
#define LED_PIN     LED_BUILTIN   // small blue LED on the NodeMCU

// ---------------- pump timing ----------------
const unsigned long MAX_RUN_MS   = 180000; // 3 min per run (~7.4 L through 20 nozzles).
                                           // Use 10000 (10 s) for bench tests.
const unsigned long WIFI_WAIT_MS = 15000;  // give up waiting for WiFi after 15 s (button still works)
const unsigned long DEBOUNCE_MS  = 50;     // ignore button bounce shorter than this

// ---------------- water-level sensor ----------------
const unsigned long PING_EVERY_MS    = 100;    // one ultrasonic ping every 0.1 s
const unsigned long ECHO_TIMEOUT_US  = 15000;  // no echo within 15 ms (= 2.5 m) -> bad reading
const int           N_PINGS          = 5;      // level = middle value of the last 5 pings (median)
const int           MIN_GOOD_PINGS   = 3;      // at least 3 of those 5 must be good
const float         SENSOR_MIN_CM    = 3.0;    // HC-SR04 cannot measure closer than this
const float         SENSOR_MAX_CM    = 250.0;  // farther than this = not our tank
const unsigned long START_CONFIRM_MS = 1000;   // at power-on: level must hold 1 s before deciding
const unsigned long LOW_CONFIRM_MS   = 2000;   // water low for 2 s before stopping (ripples, splashes)
const unsigned long OK_CONFIRM_MS    = 3000;   // water back up for 3 s before unlocking
const unsigned long FAULT_CONFIRM_MS = 3000;   // no good level for 3 s = sensor fault
const float         RESTART_MARGIN_CM = 3.0;   // unlock only at minimum + 3 cm (no on/off chatter)

// ---------------- saved settings (kept in flash after power off) ----------------
struct Settings {
  uint32_t magic;       // marks the record as ours (changes if this layout ever changes)
  float tankCm;         // sensor face -> tank BOTTOM (cm). Tank empty = this distance
  float fullCm;         // sensor face -> water when the tank is FULL (cm), only for the % shown
  float minCm;          // minimum water depth (cm). Below this the pump stops
  uint8_t sensorOn;     // 1 = protection on, 0 = sensor not fitted (no dry-run protection!)
  uint32_t sum;         // checksum of everything above
};
const uint32_t SETTINGS_MAGIC = 0x4D495332;    // "MIS2"
Settings cfg;

// water-level states (kept up here so the Arduino IDE knows the type before any function uses it)
enum LevelState { LV_STARTING, LV_OK, LV_LOW, LV_FAULT };
const char* levelName[] = {"checking", "OK", "LOW - refill the tank", "SENSOR FAULT - check its 4 wires"};

// ---------------- things the program remembers ----------------
ESP8266WebServer server(80);

bool pumpOn = false;
unsigned long pumpStartedAt = 0;
String lastPumpNote = "";             // why the pump last stopped / refused (shown on the phone)

bool lastReading = HIGH;              // button: last raw reading
bool stableState = HIGH;              // button: last reading that stayed steady
unsigned long lastChangeAt = 0;

bool wifiWasConnected = false;

LevelState level = LV_STARTING;
float pingCm[N_PINGS];                // last 5 pings (cm), -1 = bad ping
int   pingIdx = 0, pingsTaken = 0;
float distCm  = -1;                   // filtered distance sensor -> water (cm), -1 = not known yet
float waterCm = -1;                   // water depth (cm) = tankCm - distCm
unsigned long lastPingAt = 0, lastGoodAt = 0, condSince = 0;
int   condWas = -1;                   // which condition condSince is timing (see levelUpdate)


// =====================================================================
//  Saved settings: load at start, save after a change.
//  A checksum guards against a half-written or empty flash.
// =====================================================================
uint32_t settingsSum(const Settings& s) {
  const uint8_t* p = (const uint8_t*)&s;
  uint32_t h = 2166136261UL;                    // FNV-1a over every byte before "sum"
  for (size_t i = 0; i < offsetof(Settings, sum); i++) { h ^= p[i]; h *= 16777619UL; }
  return h;
}
void settingsDefaults() {
  cfg.magic = SETTINGS_MAGIC;
  cfg.tankCm = 40.0;                            // a 20 L bucket with the sensor on its lid
  cfg.fullCm = 8.0;
  cfg.minCm = 5.0;                              // pump intake must stay under water
  cfg.sensorOn = 1;
}
void settingsSave() {
  cfg.magic = SETTINGS_MAGIC;
  cfg.sum = settingsSum(cfg);
  EEPROM.put(0, cfg);
  bool ok = EEPROM.commit();
  Serial.println(ok ? "settings saved" : "ERROR: settings NOT saved (flash write failed)");
}
void settingsLoad() {
  EEPROM.begin(64);
  EEPROM.get(0, cfg);
  bool good = cfg.magic == SETTINGS_MAGIC && cfg.sum == settingsSum(cfg)
              && cfg.tankCm >= 10 && cfg.tankCm <= SENSOR_MAX_CM
              && cfg.fullCm >= SENSOR_MIN_CM && cfg.fullCm < cfg.tankCm
              && cfg.minCm >= 1 && cfg.minCm < cfg.tankCm - cfg.fullCm;
  if (!good) {
    Serial.println("No saved tank settings yet - using defaults (tank 40 cm, full 8 cm, minimum 5 cm)");
    settingsDefaults();
    settingsSave();
  }
}


// =====================================================================
//  Water-level sensor
// =====================================================================
// One ping: returns the distance in cm, or -1 if the echo was missing or impossible.
// pulseIn() gives up after ECHO_TIMEOUT_US, so this never blocks longer than ~15 ms.
float pingOnce() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);       // 10 us pulse starts a measurement
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return -1;                                    // no echo in time
  float cm = us / 58.0;                                      // sound: ~58 us per cm there and back
  if (cm < SENSOR_MIN_CM || cm > SENSOR_MAX_CM) return -1;
  return cm;
}

// After the tank size changes: work the water depth out again from the last distance
void recomputeWater() {
  if (distCm >= 0) { waterCm = cfg.tankCm - distCm; if (waterCm < 0) waterCm = 0; }
  condWas = -1;                                 // re-time the low / OK checks with the new numbers
}

// Water depth as a % of a full tank (for the phone page)
int levelPercent() {
  if (waterCm < 0) return -1;
  float span = cfg.tankCm - cfg.fullCm;
  return constrain((int)(100.0 * waterCm / span + 0.5), 0, 100);
}

// Is the pump allowed to run right now?
bool pumpAllowed() {
  if (!cfg.sensorOn) return true;               // sensor switched off: no protection
  return level == LV_OK;
}

// Why the pump may not run (plain words, for Serial and the phone)
const char* lockReason() {
  if (level == LV_LOW)   return "tank low - refill it";
  if (level == LV_FAULT) return "water sensor not answering - check its 4 wires";
  return "still checking the water level - try again in a second";
}

// Start the level measurement from scratch (power-on, or protection switched back on)
void levelRestart() {
  for (int i = 0; i < N_PINGS; i++) pingCm[i] = -1;
  pingIdx = 0; pingsTaken = 0;
  distCm = -1; waterCm = -1;
  lastGoodAt = millis();                        // the 3 s fault timer starts now
  condWas = -1;
  level = LV_STARTING;
}

void setLevel(LevelState s) {
  if (s == level) return;
  level = s;
  Serial.print("Water level: ");
  Serial.print(levelName[s]);
  if (waterCm >= 0) { Serial.print("  ("); Serial.print(waterCm, 1); Serial.print(" cm of water)"); }
  Serial.println();
}

// Runs every loop; does its work every PING_EVERY_MS.
// condWas / condSince time how long a condition has held without a break:
//   0 = water is at/above the minimum, 1 = water is below the minimum, 2 = water is above the restart level
void levelUpdate() {
  if (!cfg.sensorOn) return;
  unsigned long now = millis();
  if (now - lastPingAt < PING_EVERY_MS) return;
  lastPingAt = now;

  // 1. one new ping into the ring of the last 5
  pingCm[pingIdx] = pingOnce();
  pingIdx = (pingIdx + 1) % N_PINGS;
  if (pingsTaken < N_PINGS) pingsTaken++;

  // 2. median of the good pings (a single splash or odd echo can't move it)
  float v[N_PINGS]; int n = 0;
  for (int i = 0; i < pingsTaken; i++) if (pingCm[i] > 0) v[n++] = pingCm[i];
  if (n >= MIN_GOOD_PINGS) {
    for (int i = 1; i < n; i++) { float x = v[i]; int j = i - 1; while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; } v[j + 1] = x; }
    distCm = v[n / 2];
    waterCm = cfg.tankCm - distCm;
    if (waterCm < 0) waterCm = 0;               // reads past the bottom = empty
    lastGoodAt = now;
  }

  // 3. sensor fault: no good level for FAULT_CONFIRM_MS (also right after power-on)
  if (now - lastGoodAt > FAULT_CONFIRM_MS && pingsTaken >= N_PINGS) {
    if (level != LV_FAULT) { distCm = -1; waterCm = -1; setLevel(LV_FAULT); }
    return;
  }
  if (level == LV_FAULT) {                      // good readings again: decide afresh
    if (now - lastGoodAt > PING_EVERY_MS * 2) return;
    condWas = -1;
    setLevel(LV_STARTING);
  }
  if (waterCm < 0) return;                      // no level yet

  // 4. which condition holds now, and for how long without a break
  int cond;
  if (level == LV_LOW) cond = (waterCm >= cfg.minCm + RESTART_MARGIN_CM) ? 2 : 1;
  else                 cond = (waterCm < cfg.minCm) ? 1 : 0;
  if (cond != condWas) { condWas = cond; condSince = now; }
  unsigned long heldMs = now - condSince;

  // 5. state changes
  if (level == LV_STARTING) {
    if (heldMs >= START_CONFIRM_MS) setLevel(cond == 1 ? LV_LOW : LV_OK);
  } else if (level == LV_OK) {
    if (cond == 1 && heldMs >= LOW_CONFIRM_MS) setLevel(LV_LOW);
  } else if (level == LV_LOW) {
    if (cond == 2 && heldMs >= OK_CONFIRM_MS) setLevel(LV_OK);
  }
}


// =====================================================================
//  setPump(): the ONLY place the relay is switched.
//  Phone, button, Serial, the timer and the water-level check all call this.
// =====================================================================
void setPump(bool on, const char* source) {
  if (on && !pumpAllowed()) {                   // refuse to start a dry pump
    lastPumpNote = String("Not started: ") + lockReason();
    Serial.print("Pump NOT started (by ");
    Serial.print(source);
    Serial.print("): ");
    Serial.println(lockReason());
    return;
  }
  if (on == pumpOn) return;                     // already like that, nothing to do

  pumpOn = on;
  digitalWrite(RELAY_PIN, on ? HIGH : LOW);     // relay is active-HIGH
  if (on) { pumpStartedAt = millis(); lastPumpNote = ""; }
  else lastPumpNote = String("Stopped by ") + source;

  Serial.print("Pump ");
  Serial.print(on ? "ON" : "OFF");
  Serial.print("   (by ");
  Serial.print(source);
  Serial.println(")");
}

// Stops the pump the moment the water check says it may not run.
void checkPumpSafety() {
  if (!pumpOn || pumpAllowed()) return;
  if (level == LV_LOW)        setPump(false, "low water");
  else if (level == LV_FAULT) setPump(false, "water sensor fault");
  else                        setPump(false, "water level re-check");
}

// Safety timer: always switches the pump off after MAX_RUN_MS
void checkAutoOff() {
  if (pumpOn && millis() - pumpStartedAt >= MAX_RUN_MS) setPump(false, "auto-off timer");
}

// LED: solid = pump running, slow blink = tank low, fast blink = sensor fault, off = ready.
// (NodeMCU LED is active-LOW: writing LOW lights it.)
void ledUpdate() {
  bool lit;
  if (pumpOn) lit = true;
  else if (cfg.sensorOn && level == LV_LOW)   lit = (millis() / 500) % 2;
  else if (cfg.sensorOn && level == LV_FAULT) lit = (millis() / 100) % 2;
  else lit = false;
  digitalWrite(LED_PIN, lit ? LOW : HIGH);
}


// =====================================================================
//  WiFi: try for 15 s, then carry on without it.
// =====================================================================
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);                  // keeps retrying by itself if WiFi drops
  WiFi.begin(WIFI_NAME, WIFI_PASS);

  Serial.print("Connecting to WiFi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_WAIT_MS) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi not found. Button and Serial still work. Will keep trying in the background.");
  }
}

// Prints the phone address whenever WiFi (re)connects, even if that happens later.
void checkWiFi() {
  bool connectedNow = (WiFi.status() == WL_CONNECTED);
  if (connectedNow && !wifiWasConnected) {
    Serial.print("WiFi connected. On your phone open:  http://");
    Serial.println(WiFi.localIP());
  }
  if (!connectedNow && wifiWasConnected) {
    Serial.println("WiFi lost. Retrying in the background...");
  }
  wifiWasConnected = connectedNow;
}


// =====================================================================
//  Phone web page (refreshes itself every 3 s so the level stays live)
// =====================================================================
void handleRoot() {
  String page = "<!DOCTYPE html><html><head>"
                "<meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<meta http-equiv='refresh' content='3'>"
                "<title>Garden Mister</title><style>"
                "body{font-family:sans-serif;text-align:center;padding:20px;background:#f3f5f1}"
                "a{display:block;margin:14px auto;max-width:260px;padding:22px;font-size:26px;"
                "color:#fff;text-decoration:none;border-radius:12px}"
                ".on{background:#2e7d32}.off{background:#c62828}.dim{opacity:.35}"
                ".bar{max-width:260px;height:22px;margin:6px auto;background:#ddd;border-radius:11px;overflow:hidden}"
                ".fill{height:100%;background:#1e88e5}"
                ".warn{max-width:300px;margin:10px auto;padding:10px;border-radius:10px;background:#ffebee;color:#b71c1c;font-weight:bold}"
                "</style></head><body><h1>Garden Mister</h1>";

  page += "<h2>Pump is ";
  page += pumpOn ? "ON" : "OFF";
  page += "</h2>";

  if (pumpOn) {
    unsigned long ranFor = millis() - pumpStartedAt;
    unsigned long left = (ranFor < MAX_RUN_MS) ? (MAX_RUN_MS - ranFor + 999) / 1000 : 0;
    page += "<p>Turns off by itself in " + String(left) + " s</p>";
  } else if (lastPumpNote.length()) {
    page += "<p>" + lastPumpNote + "</p>";
  }

  // water level
  if (!cfg.sensorOn) {
    page += "<p>Water-level sensor: OFF (no dry-run protection)</p>";
  } else {
    int pct = levelPercent();
    page += "<h3>Water: ";
    page += (waterCm >= 0) ? String(waterCm, 1) + " cm (" + String(pct) + " %)" : String("--");
    page += "</h3><div class='bar'><div class='fill' style='width:" + String(pct < 0 ? 0 : pct) + "%'></div></div>";
    if (level == LV_LOW)
      page += "<div class='warn'>Tank LOW - refill.<br>Pump locked until the water is above "
              + String(cfg.minCm + RESTART_MARGIN_CM, 1) + " cm.</div>";
    else if (level == LV_FAULT)
      page += "<div class='warn'>Water sensor not answering.<br>Pump locked - check the sensor's 4 wires.</div>";
    else if (level == LV_STARTING)
      page += "<p>Checking the water level...</p>";
  }

  page += String("<a class='on") + (pumpAllowed() ? "" : " dim") + "' href='/on'>ON</a>"
          "<a class='off' href='/off'>OFF</a>"
          "</body></html>";

  server.send(200, "text/html", page);
}

// After ON/OFF, send the phone back to the main page (303 redirect),
// so refreshing the page can't switch the pump again by accident.
void goBackHome() {
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleOn()  { setPump(true,  "phone"); goBackHome(); }
void handleOff() { setPump(false, "phone"); goBackHome(); }


// =====================================================================
//  Button: press once = toggle. Debounced, acts on the press only.
// =====================================================================
void checkButton() {
  bool reading = digitalRead(BUTTON_PIN);       // HIGH = not pressed, LOW = pressed (INPUT_PULLUP)

  if (reading != lastReading) {                 // it moved: restart the steady-clock
    lastChangeAt = millis();
    lastReading = reading;
  }

  if (millis() - lastChangeAt > DEBOUNCE_MS && reading != stableState) {
    stableState = reading;
    if (stableState == LOW) {                   // a real press (not the release)
      setPump(!pumpOn, "button");
    }
  }
}


// =====================================================================
//  Serial Monitor commands
// =====================================================================
void printLevel() {
  Serial.print("Water sensor: ");
  if (!cfg.sensorOn) { Serial.println("OFF (no dry-run protection)"); }
  else {
    Serial.print(levelName[level]);
    if (distCm >= 0) {
      Serial.print(" | sensor to water "); Serial.print(distCm, 1);
      Serial.print(" cm | water "); Serial.print(waterCm, 1);
      Serial.print(" cm ("); Serial.print(levelPercent()); Serial.print(" %)");
    }
    Serial.println();
  }
  Serial.print("Settings: tank (sensor to bottom) "); Serial.print(cfg.tankCm, 1);
  Serial.print(" cm | full at "); Serial.print(cfg.fullCm, 1);
  Serial.print(" cm from sensor | pump stops below "); Serial.print(cfg.minCm, 1);
  Serial.print(" cm of water, unlocks above "); Serial.print(cfg.minCm + RESTART_MARGIN_CM, 1);
  Serial.println(" cm");
}

void printHelp() {
  Serial.println("on / off        pump on / off");
  Serial.println("level           water level and tank settings");
  Serial.println("tank <cm>       distance from the sensor face to the tank BOTTOM (tape measure)");
  Serial.println("empty           tank EMPTY: measure the distance to the bottom now and save it");
  Serial.println("full            tank FULL: measure the distance to the water now and save it (for the %)");
  Serial.println("min <cm>        pump stops when the water is shallower than this");
  Serial.println("sensor on/off   water-level protection on / off (off = no dry-run protection)");
}

void checkSerial() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  int sp = cmd.indexOf(' ');
  String first = sp > 0 ? cmd.substring(0, sp) : cmd;            // first word of the command
  float num = sp > 0 ? cmd.substring(sp + 1).toFloat() : -1;     // number after it, if any

  if      (cmd == "on")  setPump(true,  "serial");
  else if (cmd == "off") setPump(false, "serial");
  else if (cmd == "level") printLevel();
  else if (cmd == "help")  printHelp();
  else if (cmd == "sensor on")  { cfg.sensorOn = 1; levelRestart(); settingsSave(); Serial.println("water-level protection ON"); }
  else if (cmd == "sensor off") { cfg.sensorOn = 0; settingsSave(); Serial.println("water-level protection OFF - the pump can now run dry!"); }
  else if (first == "tank") {
    if (num >= 10 && num <= SENSOR_MAX_CM && num > cfg.fullCm + cfg.minCm) { cfg.tankCm = num; recomputeWater(); settingsSave(); }
    else Serial.println("tank: 10..250 cm, and more than 'full' + 'min'");
    printLevel();
  }
  else if (cmd == "empty") {
    if (distCm < 10) Serial.println("empty: no good reading right now - check the sensor (level)");
    else if (distCm <= cfg.fullCm + cfg.minCm) Serial.println("empty: that is too close - is the tank really empty?");
    else { cfg.tankCm = distCm; recomputeWater(); settingsSave(); }
    printLevel();
  }
  else if (cmd == "full") {
    if (distCm < SENSOR_MIN_CM) Serial.println("full: no good reading right now - check the sensor (level)");
    else if (distCm >= cfg.tankCm - cfg.minCm) Serial.println("full: that is nearly the bottom - is the tank really full?");
    else { cfg.fullCm = distCm; settingsSave(); }
    printLevel();
  }
  else if (first == "min") {
    if (num >= 1 && num < cfg.tankCm - cfg.fullCm) { cfg.minCm = num; condWas = -1; settingsSave(); }
    else Serial.println("min: at least 1 cm, and less than the full water depth");
    printLevel();
  }
  else Serial.println("Unknown command - type  help");
}


// =====================================================================
void setup() {
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);                 // pump OFF before anything else happens
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);                  // LED off
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(200);
  Serial.println();
  Serial.println("Garden Mister v2 starting (type  help  for commands)");

  settingsLoad();
  printLevel();

  connectWiFi();

  server.on("/",    handleRoot);
  server.on("/on",  handleOn);
  server.on("/off", handleOff);
  server.begin();

  levelRestart();                               // start measuring now (after the WiFi wait)
}

void loop() {
  levelUpdate();
  checkPumpSafety();
  checkButton();
  checkSerial();
  checkAutoOff();
  ledUpdate();
  checkWiFi();
  server.handleClient();
}
