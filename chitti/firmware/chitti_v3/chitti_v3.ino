/*
  chitti_v3.ino  -  Chitti V6 main program, version 3.0 (10 Dec 2026): FINAL TEST CODE before mapping
  Board: ESP32 30-pin (DOIT ESP32 DEVKIT V1).  Serial Monitor: 115200 baud, "Newline" line ending.
  PHONE: join WiFi "Chitti" (password chitti123), open http://192.168.4.1  (terminal + drive pad + maps)

  NEW IN v3
    Rooms      : up to 8 room slots. Each slot = a name, a strip code (number of yellow tape strips at its
                 door, 0 = no strips, e.g. the hall) and 5 WiFi spots (entry + 4 corners). A spot is a
                 "fingerprint" of EVERY WiFi network Chitti can hear and how strongly, measured 3 times while
                 Chitti turns on the spot (so the antenna direction averages out). Saved in the ESP32's flash:
                 kept after power off and after uploading new code.
    Room finder: crossing a door strip code -> it knows which door; the WiFi fingerprint decides whether it
                 went in or came out. Without strips (hall) the WiFi fingerprint alone decides.
    Strips     : yellow tape on the black granite, measured by DISTANCE driven (not time): a strip must be
                 20-90 mm long, so the small white specks in the granite are ignored. Calibrate with
                 fcal (bare floor) and ftape (sensor over the tape).
    Bumper     : any bumper press outside cleaning -> backs off 5 cm at once (cleaning already did this).
    Turret     : finer centre trim (5 us steps, or "trim <us>").
    Commands   : whole words are matched first, so "spot", "stop", "where" can never be mistaken for the
                 single-letter keys s / w. Unknown words print "unknown command" instead of doing something.
    Robustness : watchdog (a frozen program restarts in 8 s with motors off), reason for the last restart
                 printed at start-up (e.g. brownout), I2C health for gyro and bumpers (a lost bumper board
                 stops cleaning), loop-time monitor, "health" command, room data checksummed in flash.

  LIBRARY (Arduino IDE > Library Manager):  "IRremote" by Armin Joachimsmeyer, version 4.4 or newer.
  Everything else is built into the ESP32 board package (2.x or 3.x both work).

  PINS (from the wiring book)
    Wheel driver : D25 PWMA, D26 AIN1, D27 AIN2 (left wheel)   D33 PWMB, D14 BIN1, D13 BIN2 (right wheel)
    Brush driver : D12 PWMA (both side brushes, one speed)
    Turn sensors : D34 left C1, D35 right C1
    Floor sensor : VP (GPIO36) AO
    Battery      : D32 (10k / 2k divider, volts x 6)
    Blower       : RX2 (GPIO16) orange signal wire
    Sonar        : D15 TRIG, TX2 (GPIO17) ECHO (through the 1k/2k resistors)
    Servo        : D19 orange
    IR receiver  : D18
    Gyro         : D21 SDA, D22 SCL        Bumper board : D5 SDA, D4 SCL (P0 left, P1 right)
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <IRremote.hpp>
#include <esp_task_wdt.h>
#include <esp_system.h>

// ======================================================================================
// 0. TYPES (at the top so the Arduino IDE knows them before any function)
// ======================================================================================
enum MoveType { MV_NONE, MV_FWD, MV_BACK, MV_TURN, MV_SPIRAL };
enum Reason { R_RUNNING, R_DONE, R_BUMP_L, R_BUMP_R, R_BUMP_BOTH, R_SONAR, R_STUCK, R_TIMEOUT };
const char* reasonName[] = {"running", "done", "bump left", "bump right", "bump both", "sonar", "stuck", "timeout"};
enum Mode { MODE_IDLE, MODE_CLEAN, MODE_MANUAL, MODE_TEST, MODE_TEACH, MODE_DONE, MODE_ERROR };
const char* modeName[] = {"IDLE", "CLEANING", "MANUAL", "TEST", "TEACHING", "DONE", "ERROR"};
enum Pattern { PAT_SPIRAL, PAT_LANES, PAT_BOUNCE };
const char* patName[] = {"spiral", "lanes", "bounce"};
enum TestKind { T_NONE, T_CAL1M, T_TURNS, T_BUMP, T_SELF, T_FCAL, T_FTAPE };

// WiFi fingerprints
const int FP_MAX = 24;          // networks kept from one scan (strongest first)
const int FP_AP = 16;           // networks kept per saved spot
const int MAX_ROOMS = 8;        // room slots 1..8
const int MAX_SPOTS = 5;        // spot 0 = entry, 1..4 = corners
struct Fp {                     // one scan: which networks, how strong (dBm)
  uint8_t n;
  uint8_t bssid[FP_MAX][6];
  int8_t rssi[FP_MAX];
};
struct Spot {                   // one saved place in a room (average of 3 scans at 3 headings)
  uint8_t n;
  uint8_t bssid[FP_AP][6];
  int8_t rssi[FP_AP];
};
struct Room {                   // one room slot as stored in flash
  uint32_t magic;
  char name[16];
  uint8_t strips;               // tape strips at its door, 0 = none (hall)
  uint8_t used;
  Spot spot[MAX_SPOTS];
  uint32_t sum;                 // checksum of everything above
};
const uint32_t ROOM_MAGIC = 0xC3170003;
struct Acc { uint8_t b[6]; int sum; uint8_t cnt; };   // adds up one network over the 3 teach scans

// Everything printed goes to the USB Serial Monitor AND into a 10000-character memory,
// which the phone page shows as a live terminal (so no laptop is needed for the tests).
class TeeOut : public Print {
 public:
  static const int N = 10000;
  char buf[N];
  size_t head = 0;
  unsigned long total = 0;
  size_t write(uint8_t c) override { Serial.write(c); buf[head] = (char)c; head = (head + 1) % N; total++; return 1; }
  size_t write(const uint8_t* b, size_t n) override { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
  String tail() {
    size_t n = total < (unsigned long)N ? total : N, start = (head + N - n) % N;
    String s; s.reserve(n + 1);
    for (size_t i = 0; i < n; i++) s += buf[(start + i) % N];
    return s;
  }
};
TeeOut Out;

// state shared by many sections
Mode mode = MODE_IDLE;
String message = "ready";
Pattern pat = PAT_SPIRAL;
TestKind test = T_NONE;

// ======================================================================================
// 1. SETTINGS
// ======================================================================================
#include "secrets.h"                 // your WiFi name + password (copy secrets_example.h to secrets.h)
const char* WIFI_NAME = SECRET_WIFI_NAME;
const char* WIFI_PASS = SECRET_WIFI_PASS;

// pins
const int PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;      // left wheel
const int PIN_PWMB = 33, PIN_BIN1 = 14, PIN_BIN2 = 13;      // right wheel
const int PIN_BRUSH = 12;
const int PIN_ENC_L = 34, PIN_ENC_R = 35;
const int PIN_FLOOR = 36;
const int PIN_BATT = 32;
const int PIN_ESC = 16;
const int PIN_TRIG = 15, PIN_ECHO = 17;
const int PIN_SERVO = 19;
const int PIN_IR = 18;
const int PIN_SDA_GYRO = 21, PIN_SCL_GYRO = 22;
const int PIN_SDA_BUMP = 5, PIN_SCL_BUMP = 4;

// robot size (from the CAD)
const float WHEEL_DIA_MM = 44.0;
const float TRACK_MM = 210.6;          // distance between the two tyre centres
const float LANE_MM = 190.0;           // sideways step between cleaning lanes (robot is ~250 wide)
const float SONAR_AHEAD_MM = 60.0;     // how far the sonar sits in front of the wheel axle centre

// wheel turn sensor: rising edges of C1 per wheel turn. Check with "c", fine-tune with "k" then "K<real mm>".
float countsPerRev = 700.0;
float mmPerTick = 0;                   // worked out from the line above

// if a wheel or the gyro turns the wrong way, flip these (or use keys 1 / 2 / 3)
bool LEFT_INVERT = true;               // 8 Dec: both wheels ran backward on "w" -> both flipped here
bool RIGHT_INVERT = false;
float GYRO_SIGN = 1.0;                 // +1: turning left = heading goes up

// speeds (mm/s)
const float SPEED_CRUISE = 170;
const float SPEED_SLOW = 90;
const float SPEED_TURN = 80;           // each wheel, when turning on the spot
const float SPEED_BACK = 100;

// sonar distances (mm)
const int SONAR_SLOW_MM = 300;         // something this close in front: slow down
const int SONAR_STOP_MM = 130;         // this close: treat it like a bump (turn before touching)
const int SONAR_MAP_MAX_MM = 800;      // only draw objects closer than this on the map

// servo sweep: + = left of the robot's centre line
const int SWEEP_N = 5;
int sweepHalf = 40;                    // sweep = -sweepHalf .. +sweepHalf (10..40, saved, "sw<deg>")
int sweepDeg[SWEEP_N] = {-40, -20, 0, 20, 40};
void setSweep(int half) {
  sweepHalf = constrain(half, 10, 40);
  sweepDeg[0] = -sweepHalf; sweepDeg[1] = -sweepHalf / 2; sweepDeg[2] = 0; sweepDeg[3] = sweepHalf / 2; sweepDeg[4] = sweepHalf;
}
float servoUsPerDeg = 11.0;            // SG90: about 11 us of pulse per degree. Negative = servo mounted reversed

// battery (3 cells)
const float BATT_LOW_V = 10.8;         // finish cleaning
const float BATT_CRIT_V = 10.0;        // everything off

// blower / brushes
int blowerPct = 60;                    // 0..100
int brushPct = 70;                     // 0..100
const unsigned long CLEAN_TIME_MS = 25UL * 60UL * 1000UL;   // one cleaning run = 25 minutes

// bumper reflex (outside cleaning): back off this far on every new press
bool reflexOn = true;                  // saved, "reflex" toggles
const float REFLEX_MM = 50;

// room finder
const unsigned long ROOM_SCAN_EVERY_MS = 20000;   // WiFi check while cleaning
const float ROOM_SURE_DB = 4.0;        // best room this much better than the next = "sure"
const float ROOM_CHANGE_DB = 3.0;      // WiFi alone changes the room only with this margin, twice in a row
const float ROOM_NONE_DB = 12.0;       // worse than this = "not like any taught room"
const float DOOR_BIAS_DB = 4.0;        // after a door strip: trust "went in / came out" this much

// ======================================================================================
// 2. PWM OUTPUTS (works on ESP32 board package 2.x and 3.x)
// ======================================================================================
const int CH_ESC = 0, CH_SERVO = 1, CH_LEFT = 2, CH_RIGHT = 3, CH_BRUSH = 4;   // fixed PWM channels

// Channels are FIXED: the ESP32 runs PWM channels in pairs that share one timer (0+1, 2+3, 4+5 ...).
// Both channels of a pair must use the same frequency: 0 blower + 1 servo = 50 Hz,
// 2 left + 3 right wheel = 20 kHz, 4 brushes = 20 kHz.
void pwmSetup(int pin, int ch, int freq, int bits) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  bool ok = ledcAttachChannel(pin, freq, bits, ch);
  Out.printf("PWM pin %d on channel %d at %d Hz: %s\n", pin, ch, freq, ok ? "ok" : "FAILED");
#else
  ledcSetup(ch, freq, bits);
  ledcAttachPin(pin, ch);
#endif
}
void pwmWrite(int pin, int ch, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}
// 50 Hz servo-style pulse (ESC and servo): microseconds -> 16-bit duty
void pulseUs(int pin, int ch, int us) { pwmWrite(pin, ch, (uint32_t)((uint64_t)us * 65535UL / 20000UL)); }

// ======================================================================================
// 3. WHEELS: turn sensors, speed control
// ======================================================================================
volatile long encL = 0, encR = 0;          // signed tick counts
volatile int dirL = 1, dirR = 1;           // sign of the last command (one channel cannot tell direction)
// Noise filter (8 Dec: brush-motor sparks made ~180 000 false counts):
//  - a wheel's count only changes while that wheel is driven, or up to 400 ms after (coasting);
//  - edges closer than 250 us are ignored (full speed = ~1600 real edges/s = ~600 us apart).
volatile bool liveL = false, liveR = false;
volatile unsigned long lastEdgeL = 0, lastEdgeR = 0;
unsigned long driveEndL = 0, driveEndR = 0;
const unsigned long ENC_MIN_US = 250;
void IRAM_ATTR isrL() { unsigned long t = micros(); if (!liveL || t - lastEdgeL < ENC_MIN_US) return; lastEdgeL = t; encL += dirL; }
void IRAM_ATTR isrR() { unsigned long t = micros(); if (!liveR || t - lastEdgeR < ENC_MIN_US) return; lastEdgeR = t; encR += dirR; }
void readEnc(long& l, long& r) { noInterrupts(); l = encL; r = encR; interrupts(); }

float targetL = 0, targetR = 0;            // wanted wheel speeds, mm/s
float measL = 0, measR = 0;                // measured wheel speeds, mm/s
float integL = 0, integR = 0;              // speed controller memory
int pwmOutL = 0, pwmOutR = 0;              // last PWM sent (-1023..1023)
long lastEncL = 0, lastEncR = 0;
const float FF = 1023.0 / 320.0;           // PWM per mm/s (N20 140 rpm x 44 mm wheel = ~320 mm/s at full)
const float KP = 2.0, KI = 6.0;

void setWheelPwm(int pin, int ch, int in1, int in2, int pwm, bool invert) {
  if (invert) pwm = -pwm;
  if (pwm > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (pwm < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
  pwmWrite(pin, ch, abs(pwm));
}

void stopWheels() { targetL = targetR = 0; integL = integR = 0; }
bool pinFinder = false;                     // "pin <n>" test active: motor outputs are left alone until reset

// called every 20 ms: measure speed, adjust PWM
void wheelControl(float dt) {
  if (pinFinder) return;
  long l, r; readEnc(l, r);
  measL = (l - lastEncL) * mmPerTick / dt;
  measR = (r - lastEncR) * mmPerTick / dt;
  lastEncL = l; lastEncR = r;

  if (targetL == 0) { integL = 0; pwmOutL = 0; }
  else {
    float e = targetL - measL;
    integL = constrain(integL + e * dt, -150, 150);
    pwmOutL = constrain((int)(FF * targetL + KP * e + KI * integL), -1023, 1023);
  }
  if (targetR == 0) { integR = 0; pwmOutR = 0; }
  else {
    float e = targetR - measR;
    integR = constrain(integR + e * dt, -150, 150);
    pwmOutR = constrain((int)(FF * targetR + KP * e + KI * integR), -1023, 1023);
  }
  if (pwmOutL != 0) dirL = (pwmOutL > 0) ? 1 : -1;
  if (pwmOutR != 0) dirR = (pwmOutR > 0) ? 1 : -1;
  unsigned long nowMs = millis();
  if (pwmOutL != 0) driveEndL = nowMs + 400;
  if (pwmOutR != 0) driveEndR = nowMs + 400;
  liveL = (long)(driveEndL - nowMs) > 0;
  liveR = (long)(driveEndR - nowMs) > 0;
  setWheelPwm(PIN_PWMA, CH_LEFT, PIN_AIN1, PIN_AIN2, pwmOutL, LEFT_INVERT);
  setWheelPwm(PIN_PWMB, CH_RIGHT, PIN_BIN1, PIN_BIN2, pwmOutR, RIGHT_INVERT);
}

// ======================================================================================
// 4. GYRO (MPU6050 on Wire, address 0x68) - heading only
// ======================================================================================
bool gyroOk = false;
float gyroBias = 0;                        // raw reading when still
float heading = 0;                         // degrees, + = turned left since start
int gyroFailRun = 0;                       // failed reads in a row
long gyroFailTotal = 0;

bool gyroRawZ(int16_t& v) {
  Wire.beginTransmission(0x68); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(0x68, 2) < 2 || Wire.available() < 2) return false;
  v = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}
void gyroWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x68); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
bool gyroBegin() {
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() != 0) return false;
  gyroWrite(0x6B, 0x00);                   // wake up
  gyroWrite(0x1A, 0x03);                   // low-pass filter ~44 Hz
  gyroWrite(0x1B, 0x08);                   // +-500 deg/s  -> 65.5 counts per deg/s
  delay(50);
  return true;
}
void gyroCalibrate() {                     // robot must be still (~1.5 s)
  long sum = 0; int n = 0;
  for (int i = 0; i < 300; i++) { int16_t v; if (gyroRawZ(v)) { sum += v; n++; } delay(5); }
  if (n < 200) { Out.println("Gyro calibration FAILED (no answer from the gyro) - heading from wheels"); gyroOk = false; return; }
  gyroBias = (float)sum / n;
  Out.printf("Gyro bias %.1f\n", gyroBias);
  if (fabs(gyroBias) > 400) Out.println("  WARNING: gyro bias looks wrong (Chitti moved?). Keep it still and type g");
}
void gyroUpdate(float dt) {
  if (!gyroOk) return;
  int16_t raw;
  if (!gyroRawZ(raw)) {                    // a missed read: keep the last heading; 50 in a row (1 s) = gyro lost
    gyroFailTotal++;
    if (++gyroFailRun >= 50) { gyroOk = false; Out.println("GYRO LOST - heading now from the wheels (check the gyro wires)"); }
    return;
  }
  gyroFailRun = 0;
  float dps = (raw - gyroBias) / 65.5 * GYRO_SIGN;
  if (fabs(dps) < 0.3) dps = 0;            // ignore tiny drift when standing
  heading += dps * dt;
}
float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

// ======================================================================================
// 5. POSITION (odometry) + 10 cm maps
// ======================================================================================
float posX = 0, posY = 0;                  // mm, start point = (0,0), start heading = +x
long odoLastL = 0, odoLastR = 0;
float totalDist = 0;                        // mm driven (forward and back)

const int MAP_N = 90;                       // 90 x 90 cells of 10 cm = 9 m x 9 m, start in the middle
const int MAP_CELL = 100;
uint8_t gridMap[MAP_N][MAP_N];              // 0 unknown, 1 cleaned, 2 obstacle, 3 room mark
int8_t rssiMap[MAP_N][MAP_N];               // WiFi strength measured in each cell (dBm), 0 = not measured
int coveredCells = 0;

bool cellOf(float x, float y, int& i, int& j) {
  i = (int)floor(x / MAP_CELL) + MAP_N / 2; j = (int)floor(y / MAP_CELL) + MAP_N / 2;
  return !(i < 0 || j < 0 || i >= MAP_N || j >= MAP_N);
}
void markCell(float x, float y, uint8_t v) {
  int i, j; if (!cellOf(x, y, i, j)) return;
  uint8_t& c = gridMap[i][j];
  if (v == 1) { if (c == 0 || c == 2) { c = 1; coveredCells++; } }   // driven over = surely free
  else if (v == 2) { if (c == 0) c = 2; }                             // never paint over floor it drove on
  else if (v == 3) { if (c == 0 || c == 2) coveredCells++; c = 3; }
}
void odometryUpdate() {
  long l, r; readEnc(l, r);
  float dl = (l - odoLastL) * mmPerTick, dr = (r - odoLastR) * mmPerTick;
  odoLastL = l; odoLastR = r;
  float d = (dl + dr) / 2;
  if (!gyroOk) heading += (dr - dl) / TRACK_MM * 57.2958;   // no gyro: heading from the wheels
  float h = heading / 57.2958;
  posX += d * cos(h); posY += d * sin(h);
  totalDist += fabs(d);
  markCell(posX, posY, 1);
}
void markObstacleAhead(float aheadMm) {
  float h = heading / 57.2958;
  markCell(posX + aheadMm * cos(h), posY + aheadMm * sin(h), 2);
}
void clearMap() {
  memset(gridMap, 0, sizeof(gridMap)); memset(rssiMap, 0, sizeof(rssiMap));
  coveredCells = 0; posX = posY = 0; heading = 0; totalDist = 0;
}

// ======================================================================================
// 6. BUMPERS (PCF8574 bumper board on Wire1; P0 left, P1 right; pressed = 0)
//    A press must read the same twice in a row (40 ms) - one glitch can't stop or move the robot.
//    If the board stops answering for 0.5 s it is marked LOST: cleaning stops (no bumpers = unsafe),
//    and the board is looked for again every 2 s.
// ======================================================================================
#define WireB Wire1
uint8_t pcfAddr = 0;
bool bumpL = false, bumpR = false;          // debounced
bool prevBumpL = false, prevBumpR = false;  // last loop's value (to see a NEW press)
bool rawLastL = false, rawLastR = false;
bool bumperLost = false;
int bumpFailRun = 0;
long bumpFailTotal = 0;
unsigned long bumpRetryT = 0;
void stopAll(const char* why, Mode m);

uint8_t bumperFind() {
  const uint8_t tryAddr[] = {0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F};
  for (uint8_t a : tryAddr) {
    WireB.beginTransmission(a);
    if (WireB.endTransmission() == 0) {
      WireB.beginTransmission(a); WireB.write(0xFF); WireB.endTransmission();   // all pins = inputs
      return a;
    }
  }
  return 0;
}
void bumperBegin() {
  WireB.begin(PIN_SDA_BUMP, PIN_SCL_BUMP, 100000);
  pcfAddr = bumperFind();
  Out.printf("Bumper board %s (0x%02X)\n", pcfAddr ? "found" : "NOT FOUND", pcfAddr);
}
void bumperRead() {
  prevBumpL = bumpL; prevBumpR = bumpR;
  if (!pcfAddr || bumperLost) {
    if (millis() - bumpRetryT > 2000) {
      bumpRetryT = millis();
      uint8_t a = bumperFind();
      if (a) { pcfAddr = a; bumperLost = false; bumpFailRun = 0; Out.printf("Bumper board back (0x%02X)\n", a); }
    }
    return;
  }
  bool ok = WireB.requestFrom(pcfAddr, (uint8_t)1) == 1 && WireB.available();
  if (!ok) {
    bumpFailTotal++;
    if (++bumpFailRun >= 25) {
      bumperLost = true; bumpL = bumpR = false;
      Out.println("BUMPER BOARD LOST - check its 4 wires (D5 / D4 / 3.3V / GND)");
      if (mode == MODE_CLEAN) stopAll("bumper board lost - not safe to clean", MODE_ERROR);
    }
    return;
  }
  bumpFailRun = 0;
  uint8_t v = WireB.read();
  bool l = !(v & 0x01), r = !(v & 0x02);
  if (l == rawLastL && l != bumpL) { bumpL = l; Out.printf("BUMPER left %s\n", l ? "pressed" : "released"); }
  if (r == rawLastR && r != bumpR) { bumpR = r; Out.printf("BUMPER right %s\n", r ? "pressed" : "released"); }
  rawLastL = l; rawLastR = r;
}
bool newBump() { return (bumpL && !prevBumpL) || (bumpR && !prevBumpR); }

// ======================================================================================
// 7. SONAR on the servo turret
//    Each step: move servo -> wait 110 ms for it to arrive -> ping -> wait 35 ms for the echo -> store.
// ======================================================================================
int sonarMm[SWEEP_N] = {2000, 2000, 2000, 2000, 2000};
int sweepIdx = 2, sweepStep = 1;
int servoTrimUs = 0;                         // centre trim, saved ("t", "t-", "trim <us>")
bool sweepOn = true;
int fixedDeg = 0;                            // angle held when the sweep is off ("e")
int fixedMm = 2000;
int fixedPrints = 0;
int sonarPhase = 0;                          // 0 = servo moving, 1 = waiting for the echo
unsigned long sonarT = 0;
volatile unsigned long echoStart = 0, echoLen = 0;
volatile bool echoDone = false;

void IRAM_ATTR isrEcho() {
  if (digitalRead(PIN_ECHO)) echoStart = micros();
  else { echoLen = micros() - echoStart; echoDone = true; }
}
void servoTo(int deg) {
  deg = constrain(deg, -40, 40);             // never past +-40 from the centre line
  pulseUs(PIN_SERVO, CH_SERVO, 1500 + servoTrimUs + (int)(deg * servoUsPerDeg));
}
void sonarPing() {
  echoDone = false;
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
}
void sonarMapHit(int deg, int d) {
  if (d < 60 || d > SONAR_MAP_MAX_MM) return;
  float h0 = heading / 57.2958, h = (heading + deg) / 57.2958;
  float sx = posX + SONAR_AHEAD_MM * cos(h0), sy = posY + SONAR_AHEAD_MM * sin(h0);
  markCell(sx + d * cos(h), sy + d * sin(h), 2);
}
void sonarUpdate() {
  unsigned long now = millis();
  if (sonarPhase == 0) {
    if (now - sonarT >= 110) { sonarPing(); sonarPhase = 1; sonarT = now; }
    return;
  }
  if (now - sonarT < 35) return;
  int d = echoDone ? constrain((int)(echoLen * 0.1715), 20, 2000) : 2000;   // no echo = far
  if (sweepOn) {
    sonarMm[sweepIdx] = d;
    sonarMapHit(sweepDeg[sweepIdx], d);
    sweepIdx += sweepStep;
    if (sweepIdx >= SWEEP_N - 1 || sweepIdx <= 0) sweepStep = -sweepStep;
    servoTo(sweepDeg[sweepIdx]);
  } else {
    fixedMm = d;
    if (fixedPrints > 0) { fixedPrints--; Out.printf("sonar at %+d deg: %d mm\n", fixedDeg, d); }
  }
  sonarPhase = 0; sonarT = now;
}
int sonarFront() { return min(sonarMm[1], min(sonarMm[2], sonarMm[3])); }
int sonarOpenSide() { return (sonarMm[3] + sonarMm[4]) - (sonarMm[0] + sonarMm[1]); }

// ======================================================================================
// 8. FLOOR SENSOR: yellow tape strips at the doors. Number of strips = door code.
//    Strips are judged by DISTANCE driven, so speed does not matter:
//      on tape for 20..90 mm  = one strip     (white granite specks are only a few mm -> ignored)
//      on "tape" > 90 mm      = not a strip   (driving along a strip, a mat ...) -> group thrown away
//      150 mm with no new strip after the last one = the group is finished -> door code = strips counted
//    Threshold comes from calibration: fcal (bare floor, drives 60 cm) + ftape (sensor over the tape).
// ======================================================================================
int floorRaw = 0;                            // mV, average of 4 quick reads
float floorMean = 0, floorMin = 0, floorMax = 0;   // from fcal (saved)
float tapeMean = 0;                          // from ftape (saved)
float floorThr = 0, floorHyst = 0;           // worked out from the two
bool tapeAbove = true;                       // tape reads higher than the floor?
bool stripsOn = false;                       // strip reading ON (automatic after calibration, saved)
int stripMinMm = 20, stripMaxMm = 90;        // saved, "slen <min> <max>"
const float GROUP_END_MM = 150;
bool stripVerbose = false;                   // "sv": print every tape patch with its length
bool onTape = false;
float tapeStartDist = 0, lastStripEndDist = 0;
int stripCount = 0;                          // strips in the current group
int lastDoorCode = 0;
long doorReads = 0, patchIgnored = 0;
struct DoorEvent { int code; float x, y; unsigned long t; };
const int MAX_EVENTS = 20;
DoorEvent doorLog[MAX_EVENTS];
int doorLogN = 0;
void onDoorCode(int code);

bool floorCalibrated() { return floorMean > 0 && tapeMean > 0 && fabs(tapeMean - floorMean) >= 150; }
void floorCompute() {
  if (floorMean <= 0 || tapeMean <= 0) return;
  float gap = tapeMean - floorMean;
  tapeAbove = gap > 0;
  floorThr = floorMean + gap / 2;
  floorHyst = fabs(gap) * 0.15;
}
void floorUpdate() {
  int s = 0; for (int i = 0; i < 4; i++) s += analogReadMilliVolts(PIN_FLOOR);
  floorRaw = s / 4;
  if (!stripsOn || !floorCalibrated()) { onTape = false; stripCount = 0; return; }
  float v = floorRaw;
  bool tapeNow = onTape ? (tapeAbove ? v > floorThr - floorHyst / 2 : v < floorThr + floorHyst / 2)
                        : (tapeAbove ? v > floorThr + floorHyst / 2 : v < floorThr - floorHyst / 2);
  if (tapeNow && !onTape) { onTape = true; tapeStartDist = totalDist; }
  else if (!tapeNow && onTape) {
    onTape = false;
    float len = totalDist - tapeStartDist;
    if (len >= stripMinMm && len <= stripMaxMm) {
      stripCount++; lastStripEndDist = totalDist;
      Out.printf("STRIP %d (%.0f mm long)\n", stripCount, len);
    } else {
      patchIgnored++;
      if (len > stripMaxMm && stripCount > 0) { Out.printf("long patch (%.0f mm) - strip group thrown away\n", len); stripCount = 0; }
      if (stripVerbose) Out.printf("  patch %.0f mm ignored (strip = %d..%d mm)\n", len, stripMinMm, stripMaxMm);
    }
  }
  if (stripCount > 0 && !onTape && totalDist - lastStripEndDist > GROUP_END_MM) {
    int code = stripCount; stripCount = 0;
    lastDoorCode = code; doorReads++;
    if (doorLogN < MAX_EVENTS) doorLog[doorLogN++] = {code, posX, posY, millis()};
    markCell(posX, posY, 3);
    Out.printf("DOOR CODE %d read at x=%.0f y=%.0f\n", code, posX, posY);
    onDoorCode(code);
  }
}

// ======================================================================================
// 9. WIFI SIGNAL STRENGTH (home WiFi, for the WiFi map)
// ======================================================================================
float rssiAvg = 0;                           // smoothed signal strength, dBm (0 = no WiFi)
int rssiNow() { return WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0; }
void wifiSignalUpdate() {                    // every 500 ms
  int r = rssiNow();
  if (r == 0) { rssiAvg = 0; return; }
  rssiAvg = (rssiAvg == 0) ? r : rssiAvg * 0.8 + r * 0.2;
  int i, j;
  if (cellOf(posX, posY, i, j)) rssiMap[i][j] = (rssiMap[i][j] == 0) ? r : (rssiMap[i][j] * 3 + r) / 4;
}

// ======================================================================================
// 10. BATTERY, BLOWER, BRUSHES
// ======================================================================================
float battV = 12.0;
float battScale = 6.0;                       // volts per pin-volt: 10k + 2k divider = 6. Fine-tuned with "B<meter volts>"
float battReadNow() {                        // 32 quick readings averaged (WiFi bursts make single readings jump)
  uint32_t sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(PIN_BATT);
  return sum / 32.0 * battScale / 1000.0;
}
void batteryUpdate() { battV += (battReadNow() - battV) * 0.2; }
unsigned long battLowSince = 0, battCritSince = 0;
bool battLowFor(float limit, unsigned long ms, unsigned long& since) {
  if (battV >= limit) { since = 0; return false; }
  if (!since) since = millis();
  return millis() - since >= ms;
}
int blowerNowUs = 1000, blowerWantUs = 1000;
bool escOn = false;                          // false = ESC signal wire held LOW (no pulses yet)
unsigned long escArmUntil = 0;
const int ESC_START_US = 1170;               // this ESC + motor only start turning at ~17 % (Sri, 4 Dec)
void blowerOn(bool on) { blowerWantUs = (on && blowerPct > 0) ? ESC_START_US + blowerPct * (2000 - ESC_START_US) / 100 : 1000; }
void blowerUpdate() {                        // every 20 ms, 4 us steps = 0..100 % in 5 s
  if (pinFinder) return;
  if (!escOn) {
    if (blowerWantUs <= 1000) return;
    pwmSetup(PIN_ESC, CH_ESC, 50, 16); pulseUs(PIN_ESC, CH_ESC, 1000);   // first use: start the pulses at 0 %
    escOn = true; escArmUntil = millis() + 3000;
    Out.println("Blower: signal ON, ESC arming 3 s (listen for the beeps)");
    return;
  }
  if (millis() < escArmUntil) { pulseUs(PIN_ESC, CH_ESC, 1000); return; }
  if (blowerNowUs < blowerWantUs) blowerNowUs = min(blowerNowUs + 4, blowerWantUs);
  else if (blowerNowUs > blowerWantUs) blowerNowUs = max(blowerNowUs - 4, blowerWantUs);
  pulseUs(PIN_ESC, CH_ESC, blowerNowUs);
}
void brushesOn(bool on) {
  if (pinFinder) return;
  pwmWrite(PIN_BRUSH, CH_BRUSH, on ? brushPct * 1023 / 100 : 0);
}

// ======================================================================================
// 11. MOVES: one small motion at a time
// ======================================================================================
struct Move {
  MoveType type = MV_NONE;
  float dist = 0;          // mm (forward/back), 0 = until something stops it
  float head = 0;          // heading to hold (forward) or to reach (turn)
  float speed = 0;
  unsigned long tmax = 0;  // ms
  float startDist = 0;
  unsigned long t0 = 0;
  float radius = 0;        // spiral
};
Move mv;
Reason lastReason = R_DONE;
Reason lastHit = R_DONE;
unsigned long stuckSince = 0;
bool ignoreSonar = false;

void startMove(MoveType t, float dist, float head, float speed, unsigned long tmax) {
  mv.type = t; mv.dist = dist; mv.head = head; mv.speed = speed; mv.tmax = tmax;
  mv.startDist = totalDist; mv.t0 = millis(); mv.radius = 120;
  stuckSince = 0;
}

// runs every 20 ms; returns R_RUNNING until the move ends
Reason moveUpdate() {
  if (mv.type == MV_NONE) return R_DONE;
  unsigned long el = millis() - mv.t0;
  float done = totalDist - mv.startDist;
  bool forwardish = (mv.type == MV_FWD || mv.type == MV_SPIRAL);

  if (forwardish && (bumpL || bumpR)) { stopWheels(); markObstacleAhead(160); mv.type = MV_NONE; return bumpL && bumpR ? R_BUMP_BOTH : (bumpL ? R_BUMP_L : R_BUMP_R); }
  if (forwardish && !ignoreSonar && sonarFront() < SONAR_STOP_MM) { stopWheels(); markObstacleAhead(sonarFront() + 130); mv.type = MV_NONE; return R_SONAR; }
  if (el > mv.tmax) { stopWheels(); mv.type = MV_NONE; return R_TIMEOUT; }

  bool told = fabs(targetL) + fabs(targetR) > 20;
  bool moving = fabs(measL) + fabs(measR) > 15;
  if (told && !moving && el > 600) { if (!stuckSince) stuckSince = millis(); else if (millis() - stuckSince > 1500) { stopWheels(); mv.type = MV_NONE; return R_STUCK; } }
  else stuckSince = 0;

  switch (mv.type) {
    case MV_FWD: {
      if (mv.dist > 0 && done >= mv.dist) { stopWheels(); mv.type = MV_NONE; return R_DONE; }
      float sp = mv.speed;
      if (!ignoreSonar && sonarFront() < SONAR_SLOW_MM) sp = min(sp, SPEED_SLOW);
      if (mv.dist > 0 && mv.dist - done < 80) sp = min(sp, SPEED_SLOW);
      float corr = constrain(wrap180(mv.head - heading) * 4.0, -60, 60);
      targetL = sp - corr; targetR = sp + corr;
      return R_RUNNING;
    }
    case MV_BACK: {
      if (done >= mv.dist) { stopWheels(); mv.type = MV_NONE; return R_DONE; }
      targetL = -mv.speed; targetR = -mv.speed;
      return R_RUNNING;
    }
    case MV_TURN: {
      float e = wrap180(mv.head - heading);
      if (fabs(e) < 3) { stopWheels(); mv.type = MV_NONE; return R_DONE; }
      float sp = constrain(fabs(e) * 2.0, 35, SPEED_TURN);
      targetL = e > 0 ? -sp : sp; targetR = -targetL;
      return R_RUNNING;
    }
    case MV_SPIRAL: {
      mv.radius = 120 + done / 40.0;
      if (mv.radius > 700) { stopWheels(); mv.type = MV_NONE; return R_DONE; }
      float v = mv.speed;
      float w = v / mv.radius;
      targetL = v - w * TRACK_MM / 2; targetR = v + w * TRACK_MM / 2;
      return R_RUNNING;
    }
    default: return R_DONE;
  }
}

// ======================================================================================
// 12. ROOMS: slots, WiFi scans, matching, room tracking, teaching
// ======================================================================================
Room rooms[MAX_ROOMS];
Preferences prefs;
int activeRoom = -1;                         // slot being taught (0-based), set by "room <n>"
int curRoom = -1;                            // where Chitti thinks it is now (-1 = not sure)
String curRoomWhy = "";
float curRoomMargin = 0;

// ---- checksum + flash ----
uint32_t roomSum(const Room& r) {            // FNV-1a over every byte before "sum"
  const uint8_t* p = (const uint8_t*)&r;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < offsetof(Room, sum); i++) { h ^= p[i]; h *= 16777619UL; }
  return h;
}
void roomClear(int i) { memset(&rooms[i], 0, sizeof(Room)); }
int roomSpots(int i) { int n = 0; for (int k = 0; k < MAX_SPOTS; k++) if (rooms[i].spot[k].n) n++; return n; }
bool roomTaught(int i) { return i >= 0 && i < MAX_ROOMS && rooms[i].used && roomSpots(i) > 0; }
const char* roomName(int i) { return (i >= 0 && i < MAX_ROOMS && rooms[i].used) ? rooms[i].name : "?"; }
bool roomSave(int i) {
  rooms[i].magic = ROOM_MAGIC;
  rooms[i].sum = roomSum(rooms[i]);
  char key[4] = {'r', (char)('0' + i), 0, 0};
  prefs.begin("rooms", false);
  size_t w = prefs.putBytes(key, &rooms[i], sizeof(Room));
  prefs.end();
  if (w != sizeof(Room)) { Out.printf("ERROR: room %d NOT saved (flash write failed)\n", i + 1); return false; }
  return true;
}
void roomsLoad() {
  int good = 0;
  prefs.begin("rooms", true);
  for (int i = 0; i < MAX_ROOMS; i++) {
    roomClear(i);
    char key[4] = {'r', (char)('0' + i), 0, 0};
    if (!prefs.isKey(key)) continue;
    if (prefs.getBytesLength(key) != sizeof(Room)) { Out.printf("room slot %d: old format, ignored\n", i + 1); continue; }
    prefs.getBytes(key, &rooms[i], sizeof(Room));
    if (rooms[i].magic != ROOM_MAGIC || rooms[i].sum != roomSum(rooms[i])) {
      Out.printf("room slot %d: data damaged (checksum), cleared - teach it again\n", i + 1);
      roomClear(i); continue;
    }
    rooms[i].name[15] = 0;
    if (rooms[i].used) good++;
  }
  prefs.end();
  Out.printf("Rooms loaded: %d\n", good);
}

// ---- comparing fingerprints ----
int fpFind(uint8_t n, const uint8_t (*b)[6], const uint8_t* key) {
  for (int i = 0; i < n; i++) if (memcmp(b[i], key, 6) == 0) return i;
  return -1;
}
float apWeight(int r) { return constrain((r + 100) / 40.0f, 0.25f, 1.5f); }   // strong networks count more
// How different two fingerprints are, in dB (0 = identical). A = saved spot, B = scan now.
// Missing network = -95 dBm; each difference capped at 20 dB so one odd network (a phone hotspot
// that came and went) can't dominate. Networks only in B count half, and only if strong enough
// that the saved spot would have kept them.
float fpDist(uint8_t na, const uint8_t (*ba)[6], const int8_t* ra, uint8_t nb, const uint8_t (*bb)[6], const int8_t* rb) {
  float sum = 0, wsum = 0; int common = 0;
  int weakestA = -80;
  if (na >= FP_AP) { weakestA = 0; for (int i = 0; i < na; i++) if (ra[i] < weakestA) weakestA = ra[i]; weakestA += 3; }
  for (int i = 0; i < na; i++) {
    int j = fpFind(nb, bb, ba[i]);
    float vb = j >= 0 ? rb[j] : -95;
    if (j >= 0) common++;
    float d = min((float)fabs(ra[i] - vb), 20.0f), w = apWeight(ra[i]);
    sum += w * d * d; wsum += w;
  }
  for (int j = 0; j < nb; j++) {
    if (rb[j] < max(-80, weakestA)) continue;
    if (fpFind(na, ba, bb[j]) >= 0) continue;
    float d = min((float)fabs(rb[j] + 95), 20.0f), w = 0.5f * apWeight(rb[j]);
    sum += w * d * d; wsum += w;
  }
  if (wsum == 0 || common == 0) return 99;
  return sqrt(sum / wsum);
}
float spotVsScan(const Spot& s, const Fp& f) { return fpDist(s.n, s.bssid, s.rssi, f.n, f.bssid, f.rssi); }
float spotVsSpot(const Spot& a, const Spot& b) { return fpDist(a.n, a.bssid, a.rssi, b.n, b.bssid, b.rssi); }
float roomVsScan(int r, const Fp& f) {      // closest spot of that room
  float best = 99;
  for (int k = 0; k < MAX_SPOTS; k++) if (rooms[r].spot[k].n) best = min(best, spotVsScan(rooms[r].spot[k], f));
  return best;
}
// ranks all taught rooms for a scan
void rankRooms(const Fp& f, float* dist, int& best, int& second) {
  best = second = -1;
  for (int r = 0; r < MAX_ROOMS; r++) {
    dist[r] = roomTaught(r) ? roomVsScan(r, f) : 999;
    if (dist[r] >= 999) continue;
    if (best < 0 || dist[r] < dist[best]) { second = best; best = r; }
    else if (second < 0 || dist[r] < dist[second]) second = r;
  }
}

// ---- WiFi scanner (runs in the background, never blocks the motors) ----
const uint8_t SCAN_TEACH = 1, SCAN_DOOR = 2, SCAN_WHERE = 4, SCAN_PERIODIC = 8, SCAN_SHOW = 16;
uint8_t scanWant = 0, scanFor = 0;
bool scanBusy = false;
unsigned long scanT0 = 0, scanRetryT = 0;
long scansDone = 0, scansFailed = 0;
Fp lastScan;
void teachScanDone(bool ok);
void roomScanDone(uint8_t why);

void requestScan(uint8_t why) { scanWant |= why; }
void scanUpdate() {
  if (!scanBusy) {
    if (!scanWant || millis() < scanRetryT) return;
    int r = WiFi.scanNetworks(true, false, false, 120);       // async, 120 ms per channel (~1.7 s)
    if (r == WIFI_SCAN_FAILED) { scansFailed++; scanRetryT = millis() + 1000; WiFi.scanDelete(); return; }
    scanBusy = true; scanFor = scanWant; scanWant = 0; scanT0 = millis();
    return;
  }
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) {
    if (millis() - scanT0 > 8000) {                              // stuck scan: give up, try again
      WiFi.scanDelete(); scanBusy = false; scansFailed++; scanWant |= scanFor; scanRetryT = millis() + 1000;
      Out.println("WiFi scan timed out - retrying");
    }
    return;
  }
  scanBusy = false;
  if (n < 0) { scansFailed++; WiFi.scanDelete(); scanWant |= scanFor; scanRetryT = millis() + 1000; return; }
  // keep the strongest FP_MAX networks
  lastScan.n = 0;
  for (int i = 0; i < n; i++) {
    int r = WiFi.RSSI(i);
    uint8_t* b = WiFi.BSSID(i);
    if (!b || r < -95 || r >= 0) continue;
    if (lastScan.n < FP_MAX) { memcpy(lastScan.bssid[lastScan.n], b, 6); lastScan.rssi[lastScan.n] = r; lastScan.n++; }
    else {
      int w = 0; for (int k = 1; k < FP_MAX; k++) if (lastScan.rssi[k] < lastScan.rssi[w]) w = k;
      if (r > lastScan.rssi[w]) { memcpy(lastScan.bssid[w], b, 6); lastScan.rssi[w] = r; }
    }
  }
  if (scanFor & SCAN_SHOW) {
    Out.printf("WiFi scan: %d networks\n", n);
    for (int i = 0; i < n && i < 30; i++) {
      uint8_t* b = WiFi.BSSID(i);
      Out.printf("  %4d dBm  %02X%02X%02X%02X%02X%02X  ch %2d  %s\n", WiFi.RSSI(i), b[0], b[1], b[2], b[3], b[4], b[5], WiFi.channel(i), WiFi.SSID(i).c_str());
    }
  }
  WiFi.scanDelete();
  scansDone++;
  if (scanFor & SCAN_TEACH) teachScanDone(lastScan.n > 0);
  uint8_t rw = scanFor & (SCAN_DOOR | SCAN_WHERE | SCAN_PERIODIC);
  if (rw) roomScanDone(rw);
}

// ---- room tracking ----
int doorRoom = -1;                           // room whose door strip was just crossed
int doorPrior = 0;                           // +1 = probably going in, -1 = probably coming out
int candRoom = -1, candCount = 0;            // WiFi-only change must agree twice in a row
unsigned long lastPeriodicScan = 0;

int roomWithCode(int code) { for (int i = 0; i < MAX_ROOMS; i++) if (rooms[i].used && rooms[i].strips == code && code > 0) return i; return -1; }
void setRoom(int r, const String& why, float margin) {
  curRoomMargin = margin;
  if (r == curRoom) return;
  curRoom = r; curRoomWhy = why;
  Out.printf("ROOM: now in %s (%s)\n", r >= 0 ? roomName(r) : "unknown", why.c_str());
}
const char* sureText(float margin) { return margin >= ROOM_SURE_DB ? "sure" : (margin >= 2 ? "probably" : "NOT sure"); }

void onDoorCode(int code) {
  int r = roomWithCode(code);
  if (r < 0) { Out.printf("  no room has door code %d (rooms command shows the codes)\n", code); return; }
  doorRoom = r;
  doorPrior = (curRoom == r) ? -1 : 1;
  Out.printf("  door of %s - %s it? WiFi check starting\n", roomName(r), doorPrior > 0 ? "going into" : "coming out of");
  requestScan(SCAN_DOOR);
}
void roomScanDone(uint8_t why) {
  float dist[MAX_ROOMS]; int best, second;
  rankRooms(lastScan, dist, best, second);
  float margin = (best >= 0 && second >= 0) ? dist[second] - dist[best] : (best >= 0 ? 99 : 0);

  if (why & SCAN_WHERE) {
    if (best < 0) Out.println("WHERE: no rooms taught yet (room / spot commands)");
    else {
      Out.printf("WHERE: %s (difference %.1f dB) -> %s\n", roomName(best), dist[best], dist[best] > ROOM_NONE_DB ? "NOT like any taught room" : sureText(margin));
      int order[MAX_ROOMS], n = 0;
      for (int r = 0; r < MAX_ROOMS; r++) if (dist[r] < 999) order[n++] = r;
      for (int a = 0; a < n; a++) for (int b = a + 1; b < n; b++) if (dist[order[b]] < dist[order[a]]) { int t = order[a]; order[a] = order[b]; order[b] = t; }
      for (int a = 0; a < n; a++) Out.printf("   %d. %-15s %5.1f dB\n", order[a] + 1, roomName(order[a]), dist[order[a]]);
      Out.printf("   (%d networks heard; smaller dB = more alike; Chitti's current room: %s)\n", lastScan.n, roomName(curRoom));
    }
  }
  if ((why & SCAN_DOOR) && doorRoom >= 0) {
    int r = doorRoom; doorRoom = -1;
    int other = -1;
    for (int i = 0; i < MAX_ROOMS; i++) if (i != r && dist[i] < 999 && (other < 0 || dist[i] < dist[other])) other = i;
    if (!roomTaught(r) || other < 0) {
      // not enough WiFi data: strips alone (toggle in / out)
      if (doorPrior > 0) setRoom(r, "door strips only (teach WiFi spots to confirm)", 0);
      else setRoom(-1, String("left ") + roomName(r) + " by its door, next room unknown", 0);
    } else {
      float bias = (curRoom >= 0) ? DOOR_BIAS_DB : 1.5;
      float sIn = dist[r] - (doorPrior > 0 ? bias : 0);
      float sOut = dist[other] - (doorPrior < 0 ? bias : 0);
      if (sIn <= sOut) setRoom(r, String("door code ") + (int)rooms[r].strips + " + WiFi", fabs(dist[other] - dist[r]));
      else setRoom(other, String("left ") + roomName(r) + " by its door, WiFi says " + roomName(other), fabs(dist[r] - dist[other]));
    }
    candRoom = -1; candCount = 0;
  }
  if ((why & SCAN_PERIODIC) && best >= 0 && dist[best] <= ROOM_NONE_DB) {
    if (best == curRoom) { candCount = 0; curRoomMargin = margin; }
    else if (margin >= ROOM_CHANGE_DB || (curRoom < 0 && margin >= 2)) {
      if (candRoom == best) candCount++; else { candRoom = best; candCount = 1; }
      if (candCount >= 2 || (curRoom < 0 && margin >= ROOM_SURE_DB + 2)) { setRoom(best, "WiFi", margin); candCount = 0; }
    }
  }
}

// ---- teaching a spot: 3 scans at 3 headings (turns 120 deg between them), averaged ----
int teachSpot = -1;                          // spot being recorded
int teachStage = 0;                          // 1 waiting for scan, 2 turning, 3 turning back
int teachScans = 0;
float teachHead0 = 0;
unsigned long teachT = 0;
Acc acc[40];
int accN = 0;
void endTeach(const char* why) { mv.type = MV_NONE; stopWheels(); mode = MODE_IDLE; message = why; teachSpot = -1; teachStage = 0; }

void startTeach(int spotIdx) {
  if (activeRoom < 0 || !rooms[activeRoom].used) { Out.println("first choose the room: room <slot> <name> <strips>, e.g. room 1 kids 1"); return; }
  if (mode == MODE_CLEAN || mode == MODE_TEST) stopAll("teaching", MODE_IDLE);
  mv.type = MV_NONE; stopWheels(); blowerOn(false); brushesOn(false);
  mode = MODE_TEACH; message = "recording a WiFi spot";
  teachSpot = spotIdx; teachStage = 1; teachScans = 0; accN = 0; teachHead0 = heading; teachT = millis();
  Out.printf("SPOT %d (%s) of %s: 3 WiFi scans, turning 120 deg between them (~12 s). Don't touch Chitti.\n",
             spotIdx, spotIdx == 0 ? "entry" : "corner", roomName(activeRoom));
  requestScan(SCAN_TEACH);
}
void teachScanDone(bool ok) {
  if (mode != MODE_TEACH || teachStage != 1) return;
  if (!ok) { Out.println("  scan heard no networks - spot NOT saved. Is WiFi working? Try again."); endTeach("spot failed"); return; }
  for (int i = 0; i < lastScan.n; i++) {
    int k = -1; for (int a = 0; a < accN; a++) if (memcmp(acc[a].b, lastScan.bssid[i], 6) == 0) { k = a; break; }
    if (k < 0 && accN < 40) { k = accN++; memcpy(acc[k].b, lastScan.bssid[i], 6); acc[k].sum = 0; acc[k].cnt = 0; }
    if (k >= 0) { acc[k].sum += lastScan.rssi[i]; acc[k].cnt++; }
  }
  teachScans++;
  Out.printf("  scan %d of 3: %d networks\n", teachScans, lastScan.n);
  if (teachScans < 3) { startMove(MV_TURN, 0, wrap180(heading + 120), 0, 6000); teachStage = 2; return; }
  // finished: keep networks heard in at least 2 of the 3 scans (1 of 3 if there are too few)
  int need = 2, cnt2 = 0;
  for (int a = 0; a < accN; a++) if (acc[a].cnt >= 2) cnt2++;
  if (cnt2 < 3) need = 1;
  Spot sp; memset(&sp, 0, sizeof(sp));
  for (int pass = 0; pass < FP_AP; pass++) {          // pick the strongest remaining, FP_AP times
    int bestA = -1; float bestV = -200;
    for (int a = 0; a < accN; a++) {
      if (acc[a].cnt < need) continue;
      float v = (float)acc[a].sum / acc[a].cnt;
      if (v > bestV) { bestV = v; bestA = a; }
    }
    if (bestA < 0) break;
    memcpy(sp.bssid[sp.n], acc[bestA].b, 6); sp.rssi[sp.n] = (int8_t)lround(bestV); sp.n++;
    acc[bestA].cnt = 0;                              // used
  }
  if (sp.n == 0) { Out.println("  no steady networks - spot NOT saved"); endTeach("spot failed"); return; }
  rooms[activeRoom].spot[teachSpot] = sp;
  bool saved = roomSave(activeRoom);
  Out.printf("SPOT %d of %s %s: %d networks, strongest %d dBm. Room now has %d of 5 spots.\n", teachSpot, roomName(activeRoom),
             saved ? "SAVED" : "NOT SAVED", sp.n, sp.rssi[0], roomSpots(activeRoom));
  if (sp.n < 3) Out.println("  note: fewer than 3 networks - this room may be hard to tell apart");
  startMove(MV_TURN, 0, teachHead0, 0, 6000); teachStage = 3;
}
void teachUpdate() {
  if (millis() - teachT > 60000) { Out.println("teaching took too long - stopped, spot NOT saved"); endTeach("spot timeout"); return; }
  if (teachStage == 2) {
    Reason r = moveUpdate();
    if (r == R_RUNNING) return;
    if (r != R_DONE) Out.printf("  turn ended: %s (scan anyway)\n", reasonName[r]);
    teachStage = 1; requestScan(SCAN_TEACH);
  } else if (teachStage == 3) {
    Reason r = moveUpdate();
    if (r == R_RUNNING) return;
    int next = -1; for (int k = 0; k < MAX_SPOTS; k++) if (!rooms[activeRoom].spot[k].n) { next = k; break; }
    if (next >= 0) Out.printf("Drive to the next place and type spot (next = spot %d, %s)\n", next, next == 0 ? "entry" : "corner");
    else Out.printf("All 5 spots of %s done. Next room: room <slot> <name> <strips>. Type check to test.\n", roomName(activeRoom));
    endTeach("spot saved");
  }
}

// ---- reports ----
void printRooms() {
  Out.println("ROOMS (slot | name | door strips | spots: E=entry 1-4=corners, - = missing)");
  for (int i = 0; i < MAX_ROOMS; i++) {
    if (!rooms[i].used) { Out.printf("  %d  (empty)\n", i + 1); continue; }
    char s[6]; for (int k = 0; k < MAX_SPOTS; k++) s[k] = rooms[i].spot[k].n ? (k == 0 ? 'E' : (char)('0' + k)) : '-'; s[5] = 0;
    Out.printf("  %d  %-15s strips %d  spots %s%s\n", i + 1, rooms[i].name, rooms[i].strips, s, i == activeRoom ? "   <- being taught" : "");
  }
  Out.printf("Chitti thinks it is in: %s (%s)\n", roomName(curRoom), curRoom >= 0 ? curRoomWhy.c_str() : "-");
}
// leave-one-out test: each saved spot is matched against all the OTHER spots. Shows which rooms get confused.
void checkRooms() {
  int total = 0, ok = 0;
  Out.println("CHECK: every spot compared with all other spots (as if Chitti stood there now)");
  for (int r = 0; r < MAX_ROOMS; r++) {
    if (!roomTaught(r)) continue;
    for (int k = 0; k < MAX_SPOTS; k++) {
      const Spot& s = rooms[r].spot[k];
      if (!s.n) continue;
      float own = 99; for (int q = 0; q < MAX_SPOTS; q++) if (q != k && rooms[r].spot[q].n) own = min(own, spotVsSpot(rooms[r].spot[q], s));
      int other = -1; float od = 99;
      for (int o = 0; o < MAX_ROOMS; o++) {
        if (o == r || !roomTaught(o)) continue;
        for (int q = 0; q < MAX_SPOTS; q++) if (rooms[o].spot[q].n) { float d = spotVsSpot(rooms[o].spot[q], s); if (d < od) { od = d; other = o; } }
      }
      if (own >= 99 || other < 0) { Out.printf("  %-12s spot %d: needs another spot / room to compare\n", rooms[r].name, k); continue; }
      total++;
      bool good = own < od;
      if (good) ok++;
      Out.printf("  %-12s spot %d: own room %4.1f dB | nearest other: %-12s %4.1f dB -> %s\n", rooms[r].name, k, own, roomName(other), od,
                 good ? (od - own >= ROOM_SURE_DB ? "OK" : "OK but close") : "CONFUSED");
    }
  }
  Out.printf("CHECK: %d of %d spots recognised. Confused/close pairs: strips at their doors decide, or re-record those spots.\n", ok, total);
}
// text backup: one line per spot. Paste the lines back in the terminal to restore.
void exportRooms() {
  Out.println("EXPORT (copy these lines; paste them back one by one to restore):");
  for (int i = 0; i < MAX_ROOMS; i++) {
    if (!rooms[i].used) continue;
    Out.printf("RM %d %s %d -1\n", i + 1, rooms[i].name, rooms[i].strips);
    for (int k = 0; k < MAX_SPOTS; k++) {
      const Spot& s = rooms[i].spot[k];
      if (!s.n) continue;
      Out.printf("RM %d %s %d %d", i + 1, rooms[i].name, rooms[i].strips, k);
      for (int a = 0; a < s.n; a++) Out.printf(" %02X%02X%02X%02X%02X%02X:%d", s.bssid[a][0], s.bssid[a][1], s.bssid[a][2], s.bssid[a][3], s.bssid[a][4], s.bssid[a][5], s.rssi[a]);
      Out.println();
    }
  }
}
String cleanName(String n) {                 // letters, digits, - and _ only, max 15
  String o;
  for (size_t i = 0; i < n.length() && o.length() < 15; i++) { char c = n[i]; if (isalnum(c) || c == '-' || c == '_') o += c; }
  return o;
}
bool stripCodeFree(int code, int exceptSlot) {
  if (code == 0) return true;
  for (int i = 0; i < MAX_ROOMS; i++) if (i != exceptSlot && rooms[i].used && rooms[i].strips == code) return false;
  return true;
}
// "RM <slot> <name> <strips> <spot or -1> [bssid:rssi ...]"
void importLine(const String& line) {
  char buf[400]; line.toCharArray(buf, sizeof(buf));
  char* tok = strtok(buf, " ");                      // "RM"
  char* tSlot = strtok(nullptr, " "); char* tName = strtok(nullptr, " "); char* tStr = strtok(nullptr, " "); char* tSpot = strtok(nullptr, " ");
  if (!tok || !tSlot || !tName || !tStr || !tSpot) { Out.println("import: line not complete"); return; }
  int slot = atoi(tSlot) - 1, strips = atoi(tStr), sp = atoi(tSpot);
  if (slot < 0 || slot >= MAX_ROOMS || strips < 0 || strips > 6 || sp < -1 || sp >= MAX_SPOTS) { Out.println("import: bad numbers"); return; }
  String nm = cleanName(tName);
  if (!nm.length()) { Out.println("import: bad name"); return; }
  if (!rooms[slot].used || nm != rooms[slot].name) { roomClear(slot); }
  rooms[slot].used = 1; nm.toCharArray(rooms[slot].name, 16); rooms[slot].strips = strips;
  if (sp >= 0) {
    Spot s; memset(&s, 0, sizeof(s));
    char* t;
    while ((t = strtok(nullptr, " ")) && s.n < FP_AP) {
      char* colon = strchr(t, ':');
      if (!colon || colon - t != 12) continue;
      bool okHex = true;
      for (int b = 0; b < 6; b++) {
        char h[3] = {t[b * 2], t[b * 2 + 1], 0}; char* e;
        s.bssid[s.n][b] = (uint8_t)strtol(h, &e, 16); if (*e) okHex = false;
      }
      int r = atoi(colon + 1);
      if (okHex && r < 0 && r > -100) { s.rssi[s.n] = r; s.n++; }
    }
    rooms[slot].spot[sp] = s;
  }
  if (roomSave(slot)) Out.printf("import: room %d %s, spot %d restored\n", slot + 1, rooms[slot].name, sp);
}

// ======================================================================================
// 13. CLEANING PLAN
// ======================================================================================
float laneHead = 0;
int laneSide = 1;
int laneStage = 0;         // 0 lane, 1 back off, 2 first turn, 3 side step, 4 second turn, 5 retry
int failedSteps = 0;
unsigned long bounceUntil = 0;
int bounceStage = 0;
int stuckCount = 0;
unsigned long cleanStart = 0;

void cleaningEquipment(bool on) { blowerOn(on); brushesOn(on); }

void startCleaning() {
  if (battV < BATT_LOW_V) { message = "battery too low to start"; Out.printf("battery too low to start cleaning (%.2f V, needs %.1f V)\n", battV, BATT_LOW_V); return; }
  if (!pcfAddr || bumperLost) { message = "no bumper board"; Out.println("cannot clean: bumper board not answering (not safe)"); return; }
  if (!gyroOk) Out.println("note: no gyro - lanes will be less straight");
  test = T_NONE; ignoreSonar = false;
  mode = MODE_CLEAN; cleanStart = millis(); stuckCount = 0; failedSteps = 0; lastPeriodicScan = millis();
  pat = PAT_SPIRAL; startMove(MV_SPIRAL, 0, 0, SPEED_SLOW + 20, 90000);
  cleaningEquipment(true);
  message = "cleaning: spiral";
  Out.println("START cleaning (spiral)");
  requestScan(SCAN_PERIODIC);
}
void stopAll(const char* why, Mode m) {
  mv.type = MV_NONE; stopWheels(); cleaningEquipment(false);
  test = T_NONE; ignoreSonar = false; teachSpot = -1; teachStage = 0;
  mode = m; message = why;
  Out.printf("STOP: %s\n", why);
}
void startLanes() {
  pat = PAT_LANES;
  laneHead = round(heading / 90.0) * 90.0;
  startMove(MV_TURN, 0, laneHead, 0, 4000);
  laneStage = 4;
  message = "cleaning: lanes";
  Out.println("PATTERN lanes");
}
void startBounce(unsigned long ms) {
  pat = PAT_BOUNCE; bounceUntil = millis() + ms; bounceStage = 0;
  startMove(MV_FWD, 0, heading, SPEED_CRUISE, 15000);
  message = "cleaning: bounce";
  Out.println("PATTERN bounce (boxed in)");
}

void cleanPlan(Reason r) {
  lastReason = r;
  if (r != R_DONE) Out.printf("move ended: %s\n", reasonName[r]);
  if (r == R_STUCK) {
    stuckCount++;
    Out.printf("stuck (%d of 3)\n", stuckCount);
    if (stuckCount >= 3) { stopAll("stuck 3 times - please help me", MODE_ERROR); return; }
    startMove(MV_BACK, 80, 0, SPEED_BACK, 3000);
    pat = PAT_BOUNCE; bounceUntil = millis() + 20000; bounceStage = 1;
    return;
  }
  if (r == R_DONE || r == R_TIMEOUT) stuckCount = 0;
  bool hit = (r == R_BUMP_L || r == R_BUMP_R || r == R_BUMP_BOTH || r == R_SONAR);
  if (hit) lastHit = r;

  if (pat == PAT_SPIRAL) { startLanes(); return; }

  if (pat == PAT_BOUNCE) {
    if (millis() > bounceUntil && bounceStage == 0) { startLanes(); return; }
    if (bounceStage == 0) {
      lastHit = hit ? r : R_DONE;
      startMove(MV_BACK, hit ? 50 : 0, 0, SPEED_BACK, 2000); bounceStage = 1; return;
    }
    if (bounceStage == 1) {
      int side;
      if (lastHit == R_BUMP_L) side = -1;
      else if (lastHit == R_BUMP_R) side = 1;
      else side = sonarOpenSide() >= 0 ? 1 : -1;
      float ang = 90 + random(0, 70);
      startMove(MV_TURN, 0, wrap180(heading + side * ang), 0, 5000); bounceStage = 2; return;
    }
    startMove(MV_FWD, 0, heading, SPEED_CRUISE, 15000); bounceStage = 0; return;
  }

  switch (laneStage) {
    case 0: startMove(MV_BACK, hit ? 40 : 0, 0, SPEED_BACK, 2000); laneStage = 1; break;
    case 1: startMove(MV_TURN, 0, wrap180(laneHead + laneSide * 90), 0, 5000); laneStage = 2; break;
    case 2: startMove(MV_FWD, LANE_MM, wrap180(laneHead + laneSide * 90), SPEED_SLOW, 6000); laneStage = 3; break;
    case 3: {
      float stepped = totalDist - mv.startDist;
      if (hit && stepped < LANE_MM * 0.6) failedSteps++; else failedSteps = 0;
      if (failedSteps >= 2) { failedSteps = 0; startBounce(30000); return; }
      if (hit) { startMove(MV_BACK, 30, 0, SPEED_BACK, 1500); laneStage = 5; return; }
      startMove(MV_TURN, 0, wrap180(laneHead + 180), 0, 5000); laneStage = 4;
      laneHead = wrap180(laneHead + 180); laneSide = -laneSide;
      Out.println("U-turn done, next lane");
      break;
    }
    case 5:
      startMove(MV_TURN, 0, wrap180(laneHead + 180), 0, 5000); laneStage = 4;
      laneHead = wrap180(laneHead + 180); laneSide = -laneSide;
      break;
    case 4:
    default:
      startMove(MV_FWD, 0, laneHead, SPEED_CRUISE, 30000); laneStage = 0; break;
  }
}

void cleanUpdate() {
  if (millis() - cleanStart > CLEAN_TIME_MS) { stopAll("finished (25 min)", MODE_DONE); return; }
  if (battLowFor(BATT_LOW_V, 10000, battLowSince)) { stopAll("battery low - please charge", MODE_DONE); return; }
  if (millis() - lastPeriodicScan > ROOM_SCAN_EVERY_MS) { lastPeriodicScan = millis(); requestScan(SCAN_PERIODIC); }
  Reason r = moveUpdate();
  if (r != R_RUNNING) cleanPlan(r);
}

// manual driving (remote / phone / Serial) + bumper reflex
unsigned long manualUntil = 0;
void manualDrive(float l, float r, unsigned long ms) {
  if (mode == MODE_CLEAN || mode == MODE_TEST || mode == MODE_TEACH) stopAll("manual", MODE_MANUAL);
  mode = MODE_MANUAL; mv.type = MV_NONE;
  targetL = l; targetR = r; manualUntil = millis() + ms;
}
void manualHold() { if (mode == MODE_MANUAL && (targetL != 0 || targetR != 0)) manualUntil = millis() + 400; }
void manualUpdate() {
  if (mv.type != MV_NONE) {                         // bumper reflex: backing off
    Reason r = moveUpdate();
    if (r != R_RUNNING) { stopWheels(); if (r != R_DONE) Out.printf("  back-off ended: %s\n", reasonName[r]); }
    return;
  }
  if (millis() > manualUntil) stopWheels();
  if ((bumpL || bumpR) && targetL + targetR > 0) stopWheels();   // never drive forward into a pressed bumper
}
// any NEW bumper press outside cleaning / tests / teaching: stop and back off 5 cm at once
void bumperReflex() {
  if (!reflexOn || !newBump()) return;
  if (!(mode == MODE_IDLE || mode == MODE_MANUAL || mode == MODE_DONE || mode == MODE_ERROR)) return;
  mode = MODE_MANUAL; message = "bumper: backing off";
  stopWheels(); startMove(MV_BACK, REFLEX_MM, 0, SPEED_BACK, 1500);
  Out.printf("BUMP %s -> backing off %.0f mm\n", bumpL && bumpR ? "both" : (bumpL ? "left" : "right"), REFLEX_MM);
}

// ======================================================================================
// 14. TESTS (keys y, c, k, q, fcal, ftape). Each prints PASS / FAIL lines.
// ======================================================================================
int tStage = 0;
unsigned long tT0 = 0;
long tL0 = 0, tR0 = 0;
float tH0 = 0;
int tPass = 0, tFail = 0;
float fSum = 0, fMin = 0, fMax = 0; int fN = 0;
void saveSettings();

void report(bool ok, const String& line) { if (ok) tPass++; else tFail++; Out.println(String(ok ? "  PASS  " : "  FAIL  ") + line); }
void startTest(TestKind k) {
  if (mode == MODE_CLEAN || mode == MODE_TEACH) stopAll("test", MODE_IDLE);
  mv.type = MV_NONE; stopWheels();
  mode = MODE_TEST; test = k; tStage = 0; tT0 = millis(); tPass = tFail = 0;
}
void endTest() {
  mv.type = MV_NONE; stopWheels(); brushesOn(false);
  ignoreSonar = false; test = T_NONE; mode = MODE_IDLE; message = "test finished";
}
void testMark() { readEnc(tL0, tR0); tH0 = heading; tT0 = millis(); }
void floorReport() {
  if (floorMean <= 0 || tapeMean <= 0) return;
  floorCompute();
  float gap = fabs(tapeMean - floorMean);
  Out.printf("  floor %.0f mV (specks %.0f..%.0f), tape %.0f mV, difference %.0f mV, threshold %.0f mV\n", floorMean, floorMin, floorMax, tapeMean, gap, floorThr);
  if (gap < 150) { Out.println("  FAIL  tape and floor too alike (< 150 mV). Lower the sensor or check the tape. Strips stay OFF."); stripsOn = false; }
  else {
    if ((tapeAbove && floorMax > floorThr) || (!tapeAbove && floorMin < floorThr)) Out.println("  note: some specks reach the threshold - the 20 mm length rule ignores them");
    stripsOn = true;
    Out.println("  PASS  strips calibrated and ON. Test: drive over a strip group, it should print DOOR CODE <n>");
  }
  saveSettings();
}

void testUpdate() {
  unsigned long el = millis() - tT0;
  long l, r; readEnc(l, r);
  long dl = l - tL0, dr = r - tR0;

  switch (test) {
    case T_CAL1M: {
      if (tStage == 0) {
        testMark(); startMove(MV_FWD, 1000, heading, SPEED_SLOW, 20000); tStage = 1;
        Out.println("Driving 1000 mm. Measure the real distance, then type K followed by it, e.g. K950");
        return;
      }
      Reason rs = moveUpdate();
      if (rs == R_RUNNING) return;
      float want = 1000.0 / mmPerTick;
      Out.printf("1 m drive ended (%s)\n", reasonName[rs]);
      Out.printf("  left counts %ld, right counts %ld, 1 m should be %.0f each\n", dl, dr, want);
      float diff = 100.0 * fabs((float)(dl - dr)) / max(1L, max(labs(dl), labs(dr)));
      report(dl > 0 && dr > 0, "both counts went UP while driving forward");
      report(diff < 5, String("left and right counts within 5 % (") + String(diff, 1) + " %)");
      report(fabs(wrap180(heading - tH0)) < 4, String("heading held straight (") + String(wrap180(heading - tH0), 1) + " deg)");
      endTest(); return;
    }
    case T_TURNS: {
      if (tStage == 0) { Out.printf("Wheel-turn test: LEFT wheel, %.0f counts = 1 turn\n", countsPerRev); testMark(); targetL = 50; tStage = 1; return; }
      if (tStage == 1) {
        if (dl >= countsPerRev || el > 10000) {
          stopWheels();
          report(dl >= countsPerRev, String("left counter reached one turn (") + dl + " counts)");
          report(labs(dr) < 5, String("right counter stayed still while left turned (") + dr + ")");
          tStage = 2; tT0 = millis();
        }
        return;
      }
      if (tStage == 2) { if (el > 800) { Out.println("Now RIGHT wheel"); testMark(); targetR = 50; tStage = 3; } return; }
      if (tStage == 3) {
        if (dr >= countsPerRev || el > 10000) {
          stopWheels();
          report(dr >= countsPerRev, String("right counter reached one turn (") + dr + " counts)");
          report(labs(dl) < 5, String("left counter stayed still while right turned (") + dl + ")");
          Out.println("  LOOK: did each tape mark stop where it started? If not, fine-tune with k / K.");
          Out.printf("Wheel-turn test: %d pass, %d fail\n", tPass, tFail);
          endTest();
        }
        return;
      }
      return;
    }
    case T_BUMP: {
      if (tStage == 0) {
        ignoreSonar = true; startMove(MV_FWD, 0, heading, SPEED_SLOW, 20000); tStage = 1;
        Out.println("Bump test: driving slowly forward until a bumper touches (sonar ignored)");
        return;
      }
      if (tStage == 1) {
        Reason rs = moveUpdate(); if (rs == R_RUNNING) return;
        bool hit = (rs == R_BUMP_L || rs == R_BUMP_R || rs == R_BUMP_BOTH);
        report(hit, String("stopped by the bumper (") + reasonName[rs] + ")");
        if (!hit) { endTest(); return; }
        lastHit = rs; ignoreSonar = false;
        testMark(); startMove(MV_BACK, 100, 0, SPEED_BACK, 4000); tStage = 2; return;
      }
      if (tStage == 2) {
        Reason rs = moveUpdate(); if (rs == R_RUNNING) return;
        report(dl < 0 && dr < 0, String("backed off (counts L ") + dl + " R " + dr + ")");
        int side = (lastHit == R_BUMP_L) ? -1 : 1;
        testMark(); startMove(MV_TURN, 0, wrap180(heading + side * 90), 0, 6000); tStage = 3; return;
      }
      if (tStage == 3) {
        Reason rs = moveUpdate(); if (rs == R_RUNNING) return;
        float turned = wrap180(heading - tH0);
        bool rightWay = (lastHit == R_BUMP_L) ? turned < -60 : turned > 60;
        report(rightWay, String("turned away from the hit side (") + String(turned, 0) + " deg, + = left)");
        Out.printf("Bump test: %d pass, %d fail\n", tPass, tFail);
        endTest(); return;
      }
      return;
    }
    case T_SELF: {
      if (tStage == 0) {
        Out.println("=== SELF TEST ===");
        report(gyroOk, "gyro found");
        report(pcfAddr != 0 && !bumperLost, "bumper board found");
        report(pcfAddr && !bumpL && !bumpR, "bumpers not stuck pressed");
        report(battV > 10.5 && battV < 12.9, String("battery in range (") + String(battV, 2) + " V)");
        report(WiFi.status() == WL_CONNECTED, String("WiFi connected (") + rssiNow() + " dBm)");
        bool echo = false; for (int i = 0; i < SWEEP_N; i++) if (sonarMm[i] < 2000) echo = true;
        report(echo, "sonar hears echoes (needs a wall or object within 2 m)");
        report(floorRaw > 50 && floorRaw < 3200, String("floor sensor reading sensible (") + floorRaw + " mV)");
        report(floorCalibrated(), "floor strips calibrated (fcal + ftape)");
        int taught = 0; for (int i = 0; i < MAX_ROOMS; i++) if (roomTaught(i)) taught++;
        Out.printf("  info  rooms taught: %d\n", taught);
        Out.println("  Driving forward 1.5 s...");
        testMark(); targetL = targetR = SPEED_SLOW; tStage = 1; return;
      }
      if (tStage == 1) {
        if (bumpL || bumpR) { stopWheels(); report(false, "something touched the bumper - clear the space and run y again"); endTest(); return; }
        if (el < 1500) return;
        stopWheels();
        float want = SPEED_SLOW * 1.5 / mmPerTick;
        float diff = 100.0 * fabs((float)(dl - dr)) / max(1L, max(labs(dl), labs(dr)));
        report(dl > want * 0.4, String("left wheel counter counting forward (") + dl + ")");
        report(dr > want * 0.4, String("right wheel counter counting forward (") + dr + ")");
        report(diff < 15, String("both wheels similar (") + String(diff, 0) + " % apart)");
        report(fabs(wrap180(heading - tH0)) < 8, String("drove roughly straight (") + String(wrap180(heading - tH0), 1) + " deg)");
        tStage = 2; tT0 = millis(); return;
      }
      if (tStage == 2) { if (el > 700) { Out.println("  Turning left on the spot 1.5 s..."); testMark(); targetL = -SPEED_TURN; targetR = SPEED_TURN; tStage = 3; } return; }
      if (tStage == 3) {
        if (el < 1500) return;
        stopWheels();
        float gyroTurn = wrap180(heading - tH0);
        float wheelTurn = (dr - dl) * mmPerTick / TRACK_MM * 57.2958;
        report(dl < 0 && dr > 0, String("wheels turned opposite ways (L ") + dl + " R " + dr + ")");
        if (gyroOk) {
          if (gyroTurn < -15) report(false, String("gyro turned the WRONG way (") + String(gyroTurn, 0) + " deg) - type 3 to flip");
          else report(gyroTurn > 15, String("gyro saw a left turn (") + String(gyroTurn, 0) + " deg)");
          float ratio = (wheelTurn != 0) ? gyroTurn / wheelTurn : 0;
          report(ratio > 0.5 && ratio < 1.6, String("gyro and wheels agree (gyro ") + String(gyroTurn, 0) + ", wheels " + String(wheelTurn, 0) + " deg)");
        }
        Out.println("  Side brushes on for 2 s - LOOK: both spinning?");
        brushesOn(true); tStage = 4; tT0 = millis(); return;
      }
      if (tStage == 4) {
        if (el < 2000) return;
        brushesOn(false);
        Out.printf("=== SELF TEST: %d pass, %d fail ===\n", tPass, tFail);
        endTest(); return;
      }
      return;
    }
    // ---- fcal: drive 60 cm over BARE granite, learn its reading and its specks ----
    case T_FCAL: {
      if (tStage == 0) {
        fSum = 0; fN = 0; fMin = 5000; fMax = 0;
        startMove(MV_FWD, 600, heading, SPEED_SLOW, 15000); tStage = 1;
        Out.println("Floor calibration: driving 60 cm over bare floor (no tape in the way)...");
        return;
      }
      fSum += floorRaw; fN++; fMin = min(fMin, (float)floorRaw); fMax = max(fMax, (float)floorRaw);
      Reason rs = moveUpdate(); if (rs == R_RUNNING) return;
      if (fN < 30) { report(false, String("too few readings (move ended: ") + reasonName[rs] + ")"); endTest(); return; }
      floorMean = fSum / fN; floorMin = fMin; floorMax = fMax;
      Out.printf("  bare floor: average %.0f mV, lowest %.0f, highest %.0f (%d readings)\n", floorMean, floorMin, floorMax, fN);
      if (tapeMean > 0) floorReport(); else { saveSettings(); Out.println("  now put the floor sensor over a tape strip and type ftape"); }
      endTest(); return;
    }
    // ---- ftape: robot still, floor sensor exactly over the tape, 1 s average ----
    case T_FTAPE: {
      if (tStage == 0) { fSum = 0; fN = 0; tStage = 1; Out.println("Reading the tape for 1 s (keep Chitti still)..."); return; }
      fSum += floorRaw; fN++;
      if (fN < 50) return;
      tapeMean = fSum / fN;
      Out.printf("  tape: %.0f mV\n", tapeMean);
      if (floorMean > 0) floorReport(); else { saveSettings(); Out.println("  now type fcal with Chitti on bare floor, 60 cm clear in front"); }
      endTest(); return;
    }
    default: endTest(); return;
  }
}

// ======================================================================================
// 15. IR REMOTE - filtered so one press = one action
// ======================================================================================
enum { S_POWER, S_OK, S_UP, S_DOWN, S_LEFT, S_RIGHT, S_VOLUP, S_VOLDN, S_1, S_2, S_3, IR_SLOTS };
const char* irSlotName[IR_SLOTS] = {"POWER (start / stop)", "OK (stop)", "UP (forward)", "DOWN (back)", "LEFT (turn left)",
                                    "RIGHT (turn right)", "VOL+ (blower up)", "VOL- (blower down)", "1 (spiral)", "2 (lanes)", "3 (bounce)"};
uint16_t irCode[IR_SLOTS] = {0x45, 0x40, 0x09, 0x07, 0x44, 0x43, 0x46, 0x15, 0x0C, 0x18, 0x5E};   // Elegoo remote
uint16_t irAddr = 0;
uint8_t irProto = 0;            // 0 = not learned: accept any remote
uint16_t irNew[IR_SLOTS];
uint16_t irNewAddr = 0; uint8_t irNewProto = 0;
int irLearnSlot = -1;
bool irTest = false;
uint16_t lastIrCmd = 0xFFFF;
unsigned long lastIrT = 0;
long irAccepted = 0, irIgnored = 0;
const unsigned long IR_SAME_GAP_MS = 350;

void command(const String& c);
void handleLine(String s);
int irSlotOf(uint16_t cmd) { for (int i = 0; i < IR_SLOTS; i++) if (irCode[i] == cmd) return i; return -1; }
bool isArrow(int s) { return s == S_UP || s == S_DOWN || s == S_LEFT || s == S_RIGHT; }

void irLearnPress(uint8_t proto, uint16_t addr, uint16_t cmd) {
  if (irLearnSlot == 0) { irNewProto = proto; irNewAddr = addr; }
  else if (proto != irNewProto || addr != irNewAddr) { Out.println("  that came from a different remote - press again"); return; }
  for (int i = 0; i < irLearnSlot; i++) if (irNew[i] == cmd) { Out.println("  that button is already used - press a different one"); return; }
  irNew[irLearnSlot] = cmd;
  Out.printf("  %s = 0x%02X\n", irSlotName[irLearnSlot], cmd);
  irLearnSlot++;
  if (irLearnSlot < IR_SLOTS) { Out.printf("Press the button for: %s\n", irSlotName[irLearnSlot]); return; }
  memcpy(irCode, irNew, sizeof(irCode)); irProto = irNewProto; irAddr = irNewAddr; irLearnSlot = -1;
  saveSettings();
  Out.printf("Remote learned (%s, address 0x%04X). Other remotes are now ignored.\n", getProtocolString((decode_type_t)irProto), irAddr);
}

void irUpdate() {
  if (!IrReceiver.decode()) return;
  IRData d = IrReceiver.decodedIRData;
  IrReceiver.resume();
  unsigned long now = millis();
  const char* why = nullptr;
  bool rep = d.flags & (IRDATA_FLAGS_IS_REPEAT | IRDATA_FLAGS_IS_AUTO_REPEAT);

  if (d.protocol == UNKNOWN) why = "noise";
  else if (d.flags & IRDATA_FLAGS_PARITY_FAILED) why = "broken signal";
  else if (irLearnSlot < 0 && irProto != 0 && (d.protocol != (decode_type_t)irProto || d.address != irAddr)) why = "other remote";
  else if (rep || (d.command == lastIrCmd && now - lastIrT < IR_SAME_GAP_MS)) {
    lastIrT = now;
    if (irLearnSlot < 0 && isArrow(irSlotOf(d.command))) manualHold();
    why = "repeat of the same press";
  }
  if (why) { irIgnored++; if (irTest) Out.printf("   (ignored: %s)\n", why); return; }

  lastIrCmd = d.command; lastIrT = now; irAccepted++;
  if (irLearnSlot >= 0) { irLearnPress((uint8_t)d.protocol, d.address, d.command); return; }

  int s = irSlotOf(d.command);
  if (irTest || s < 0)
    Out.printf("IR press #%ld: %s   (%s, address 0x%04X, code 0x%02X)\n", irAccepted, s >= 0 ? irSlotName[s] : "button not used",
                  getProtocolString(d.protocol), d.address, d.command);
  switch (s) {
    case S_POWER: command(mode == MODE_CLEAN ? "stop" : "start"); break;
    case S_OK:    command("stop"); break;
    case S_UP:    command("f"); break;
    case S_DOWN:  command("b"); break;
    case S_LEFT:  command("l"); break;
    case S_RIGHT: command("r"); break;
    case S_VOLUP: command("up"); break;
    case S_VOLDN: command("dn"); break;
    case S_1:     command("spiral"); break;
    case S_2:     command("lanes"); break;
    case S_3:     command("bounce"); break;
    default: break;
  }
}

// ======================================================================================
// 16. SAVED SETTINGS (kept after power off and after uploading new code)
// ======================================================================================
void loadSettings() {
  prefs.begin("chitti", true);
  countsPerRev = prefs.getFloat("cpr", countsPerRev);
  servoTrimUs = prefs.getInt("trim", 0);
  servoUsPerDeg = prefs.getFloat("spd", servoUsPerDeg);
  LEFT_INVERT = prefs.getBool("invL2", LEFT_INVERT);
  RIGHT_INVERT = prefs.getBool("invR2", RIGHT_INVERT);
  GYRO_SIGN = prefs.getFloat("gsign", GYRO_SIGN);
  setSweep(prefs.getInt("swh", 40));
  battScale = prefs.getFloat("bscale", battScale);
  floorMean = prefs.getFloat("fmean", 0); floorMin = prefs.getFloat("fmin", 0); floorMax = prefs.getFloat("fmax", 0);
  tapeMean = prefs.getFloat("ftape", 0);
  stripsOn = prefs.getBool("sOn", false);
  stripMinMm = prefs.getInt("smin", stripMinMm); stripMaxMm = prefs.getInt("smax", stripMaxMm);
  reflexOn = prefs.getBool("reflex", true);
  if (prefs.isKey("irc")) {
    prefs.getBytes("irc", irCode, sizeof(irCode));
    irAddr = prefs.getUShort("irad", 0); irProto = prefs.getUChar("irpr", 0);
  }
  prefs.end();
  // sanity limits: a damaged value must not make the robot do something wild
  if (countsPerRev < 100 || countsPerRev > 5000) countsPerRev = 700;
  if (fabs(servoUsPerDeg) < 5 || fabs(servoUsPerDeg) > 20) servoUsPerDeg = 11;
  servoTrimUs = constrain(servoTrimUs, -300, 300);
  if (battScale < 4 || battScale > 8) battScale = 6;
  floorCompute();
  if (!floorCalibrated()) stripsOn = false;
  mmPerTick = PI * WHEEL_DIA_MM / countsPerRev;
}
void saveSettings() {
  prefs.begin("chitti", false);
  prefs.putFloat("cpr", countsPerRev); prefs.putInt("trim", servoTrimUs); prefs.putFloat("spd", servoUsPerDeg);
  prefs.putBool("invL2", LEFT_INVERT); prefs.putBool("invR2", RIGHT_INVERT); prefs.putFloat("gsign", GYRO_SIGN);
  prefs.putFloat("bscale", battScale); prefs.putInt("swh", sweepHalf);
  prefs.putFloat("fmean", floorMean); prefs.putFloat("fmin", floorMin); prefs.putFloat("fmax", floorMax); prefs.putFloat("ftape", tapeMean);
  prefs.putBool("sOn", stripsOn); prefs.putInt("smin", stripMinMm); prefs.putInt("smax", stripMaxMm);
  prefs.putBool("reflex", reflexOn);
  if (irProto != 0) { prefs.putBytes("irc", irCode, sizeof(irCode)); prefs.putUShort("irad", irAddr); prefs.putUChar("irpr", irProto); }
  prefs.end();
  mmPerTick = PI * WHEEL_DIA_MM / countsPerRev;
  Out.println("settings saved");
}

// ======================================================================================
// 17. PHONE PAGE
// ======================================================================================
WebServer server(80);
bool webOn = false;

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Chitti</title><style>body{font-family:sans-serif;text-align:center;margin:8px}
button{font-size:18px;margin:4px;padding:12px 16px;border-radius:10px;border:0;background:#1f5fa8;color:#fff;touch-action:none;user-select:none}
.r{background:#d22}.g{background:#2a2}.o{background:#a60}#s{font-size:15px;text-align:left;display:inline-block}
canvas{border:1px solid #888;width:90vw;max-width:450px;image-rendering:pixelated}</style></head><body>
<h2>Chitti</h2><div id='s'>...</div><br>
<button class='g' onclick="c('start')">START</button><button class='r' onclick="c('stop')">STOP</button><br>
<small>hold an arrow to keep driving</small><br>
<button id='bf'>&#9650;</button><br><button id='bl'>&#9664;</button><button id='bb'>&#9660;</button><button id='br'>&#9654;</button><br>
<button onclick="c('up')">blower +</button><button onclick="c('dn')">blower -</button><br>
<h3>Rooms</h3>
<button class='o' onclick="k('rooms')">rooms</button><button class='o' onclick="k('spot')">spot</button><button class='o' onclick="k('where')">where</button><button class='o' onclick="k('check')">check</button><br>
<button onclick="w=!w;m()" id='mb'>show WiFi map</button><br>
<canvas id='m' width='90' height='90'></canvas><p id='lg'></p>
<h3>Terminal</h3>
<div>
<button onclick="k('h')">h help</button><button onclick="k('p')">p sensors</button><button onclick="k('l')">l live</button><button onclick="k('health')">health</button><br>
<button onclick="k('y')">y self test</button><button onclick="k('k')">k 1 m</button><button onclick="k('q')">q bump</button><button onclick="k('F')">F floor</button><br>
<button class='r' onclick="k('x')">x STOP ALL</button><button onclick="if(confirm('Restart the ESP32?'))k('reset')">restart ESP32</button></div>
<pre id='t' style='text-align:left;background:#111;color:#0f0;font:12px monospace;padding:6px;height:40vh;overflow-y:auto;white-space:pre-wrap'></pre>
<input id='in' placeholder='type a command, e.g. room 1 kids 1' autocapitalize='off' autocorrect='off' autocomplete='off' spellcheck='false' style='font-size:18px;width:60%' onkeydown="if(event.key=='Enter')sendL()"><button onclick='sendL()'>Send</button>
<script>
var w=false;
function c(x){fetch('/cmd?c='+x)}
function hold(id,x){var b=document.getElementById(id),t=null;
function go(e){e.preventDefault();if(t)return;c(x);t=setInterval(function(){c(x)},250);}
function st(){if(t){clearInterval(t);t=null;}}
b.addEventListener('pointerdown',go);b.addEventListener('pointerup',st);b.addEventListener('pointerleave',st);b.addEventListener('pointercancel',st);}
hold('bf','f');hold('bb','b');hold('bl','l');hold('br','r');
function s(){fetch('/state').then(r=>r.json()).then(d=>{document.getElementById('s').innerHTML=
'Mode: <b>'+d.mode+'</b> ('+d.msg+')<br>Room: <b>'+d.rm+'</b> '+d.rc+'<br>Pattern: '+d.pat+'<br>Battery: <b>'+d.bat+' V</b><br>Position: x '+d.x+' y '+d.y+' mm, heading '+d.h+'&deg;<br>'+
'Cleaned: '+d.cov+' m&sup2;, driven '+d.dist+' m<br>Sonar (R..L): '+d.son+' mm<br>Bumpers L/R: '+d.bl+'/'+d.br+'<br>Floor: '+d.fl+' mV '+d.tp+', last door code: '+d.room+'<br>WiFi: '+d.rssi+' dBm<br>Blower '+d.blow+' %'});}
function m(){document.getElementById('mb').innerText=w?'show cleaning map':'show WiFi map';
document.getElementById('lg').innerText=w?'red = weak WiFi, green = strong, grey = not measured':'green = cleaned, red = obstacle, purple = door strips, blue = Chitti';
fetch(w?'/wmap':'/map').then(r=>r.text()).then(t=>{var g=document.getElementById('m').getContext('2d');var p=t.split('|');var q=p[0];
for(var i=0;i<90;i++)for(var j=0;j<90;j++){var v=q[i*90+j];
if(w){g.fillStyle=v=='0'?'#eee':'hsl('+((v.charCodeAt(0)-65)*5)+',75%,50%)';}
else{g.fillStyle=v=='1'?'#7c7':(v=='2'?'#d33':(v=='3'?'#a3d':'#eee'));}
g.fillRect(i,89-j,1,1);}
var xy=p[1].split(',');g.fillStyle='#24f';g.fillRect(+xy[0]-1,89-xy[1]-1,3,3);});}
function k(x){fetch('/line?s='+encodeURIComponent(x))}
function sendL(){var i=document.getElementById('in');if(i.value){k(i.value);i.value='';}}
function L(){fetch('/log').then(r=>r.text()).then(t=>{var T=document.getElementById('t');var end=T.scrollTop+T.clientHeight>=T.scrollHeight-5;T.textContent=t;if(end)T.scrollTop=T.scrollHeight;});}
setInterval(s,1000);setInterval(m,3000);setInterval(L,1000);s();m();L();
</script></body></html>)HTML";

void handleRoot() { server.send_P(200, "text/html", PAGE); }
void handleState() {
  char son[60];
  snprintf(son, sizeof(son), "%d %d %d %d %d", sonarMm[0], sonarMm[1], sonarMm[2], sonarMm[3], sonarMm[4]);
  String j = "{";
  j += "\"mode\":\"" + String(modeName[mode]) + "\",\"msg\":\"" + message + "\",\"pat\":\"" + String(patName[pat]) + "\"";
  j += ",\"bat\":" + String(battV, 2) + ",\"x\":" + String((int)posX) + ",\"y\":" + String((int)posY) + ",\"h\":" + String((int)wrap180(heading));
  j += ",\"cov\":" + String(coveredCells * 0.01, 2) + ",\"dist\":" + String(totalDist / 1000.0, 1);
  j += ",\"son\":\"" + String(son) + "\",\"bl\":" + String((int)bumpL) + ",\"br\":" + String((int)bumpR);
  j += ",\"fl\":" + String(floorRaw) + ",\"tp\":\"" + String(!stripsOn ? "(strips off)" : (onTape ? "(TAPE)" : "")) + "\"";
  j += ",\"room\":" + String(lastDoorCode) + ",\"rssi\":" + String((int)rssiAvg);
  j += ",\"rm\":\"" + String(roomName(curRoom)) + "\",\"rc\":\"" + String(curRoom >= 0 ? sureText(curRoomMargin) : "") + "\"";
  j += ",\"blow\":" + String(blowerPct) + "}";
  server.send(200, "application/json", j);
}
String robotCell() { int i, j; cellOf(posX, posY, i, j); return "|" + String(i) + "," + String(j); }
void handleMap() {
  String s; s.reserve(MAP_N * MAP_N + 16);
  for (int i = 0; i < MAP_N; i++) for (int j = 0; j < MAP_N; j++) s += (char)('0' + gridMap[i][j]);
  s += robotCell();
  server.send(200, "text/plain", s);
}
void handleWifiMap() {                       // one letter per cell: A = -95 dBm (weak) ... Z = -45 dBm (strong)
  String s; s.reserve(MAP_N * MAP_N + 16);
  for (int i = 0; i < MAP_N; i++) for (int j = 0; j < MAP_N; j++) {
    int r = rssiMap[i][j];
    s += (r == 0) ? '0' : (char)('A' + constrain((r + 95) / 2, 0, 25));
  }
  s += robotCell();
  server.send(200, "text/plain", s);
}
void handleCmd() { if (server.hasArg("c")) command(server.arg("c")); server.send(200, "text/plain", "ok"); }
void handleLog() { server.send(200, "text/plain", Out.tail()); }
void handleLineWeb() {
  if (server.hasArg("s")) { Out.printf("> %s\n", server.arg("s").c_str()); handleLine(server.arg("s")); }
  server.send(200, "text/plain", "ok");
}
void startWeb() {
  server.on("/", handleRoot); server.on("/state", handleState); server.on("/map", handleMap);
  server.on("/wmap", handleWifiMap); server.on("/cmd", handleCmd);
  server.on("/log", handleLog); server.on("/line", handleLineWeb);
  server.begin(); webOn = true;
  Out.println("Phone page: join WiFi 'Chitti' (password chitti123), open http://192.168.4.1");
  if (WiFi.status() == WL_CONNECTED) { Out.print("  or on the home WiFi: http://"); Out.println(WiFi.localIP()); }
}

// ======================================================================================
// 18. HEALTH: watchdog, restart reason, loop time
// ======================================================================================
unsigned long loopMaxUs = 0, loopMaxShownUs = 0;
const char* resetText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power switched on";
    case ESP_RST_SW: return "restart command";
    case ESP_RST_PANIC: return "PROGRAM CRASH";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "WATCHDOG (program froze)";
    case ESP_RST_BROWNOUT: return "BROWNOUT (voltage dipped - battery low or blower start?)";
    case ESP_RST_EXT: return "EN pin";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    default: return "other";
  }
}
void watchdogStart() {                       // program frozen for 8 s -> restart (motors stop at restart)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {8000, 0, true};       // timeout ms, idle cores watched (none), restart on timeout
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(8, true);
#endif
  esp_task_wdt_add(NULL);
}
void printHealth() {
  Out.printf("HEALTH: up %lu s | last restart: %s | free memory %u bytes\n", millis() / 1000, resetText(), (unsigned)ESP.getFreeHeap());
  Out.printf("  slowest loop %.1f ms (last 5 s) | gyro %s, missed reads %ld | bumper board %s, missed reads %ld\n",
             loopMaxShownUs / 1000.0, gyroOk ? "ok" : "MISSING", gyroFailTotal, (pcfAddr && !bumperLost) ? "ok" : "MISSING", bumpFailTotal);
  Out.printf("  WiFi %s %d dBm | scans ok %ld, failed %ld | door codes read %ld, patches ignored %ld | bumper reflex %s\n",
             WiFi.status() == WL_CONNECTED ? "connected" : "NOT connected", rssiNow(), scansDone, scansFailed, doorReads, patchIgnored, reflexOn ? "on" : "off");
}

// ======================================================================================
// 19. COMMANDS (phone buttons, remote and typed lines all end up here)
// ======================================================================================
void command(const String& c) {
  if (c == "start") { if (mode != MODE_CLEAN) startCleaning(); }
  else if (c == "stop") stopAll("stopped by you", MODE_IDLE);
  else if (c == "f") manualDrive(SPEED_CRUISE, SPEED_CRUISE, 400);
  else if (c == "b") manualDrive(-SPEED_BACK, -SPEED_BACK, 400);
  else if (c == "l") manualDrive(-SPEED_TURN, SPEED_TURN, 400);
  else if (c == "r") manualDrive(SPEED_TURN, -SPEED_TURN, 400);
  else if (c == "up") { blowerPct = min(100, blowerPct + 10); if (mode == MODE_CLEAN) blowerOn(true); Out.printf("blower %d %%\n", blowerPct); }
  else if (c == "dn") { blowerPct = max(0, blowerPct - 10); if (mode == MODE_CLEAN) blowerOn(true); Out.printf("blower %d %%\n", blowerPct); }
  else if (c == "spiral") { if (mode == MODE_CLEAN) { pat = PAT_SPIRAL; startMove(MV_SPIRAL, 0, 0, SPEED_SLOW + 20, 90000); Out.println("PATTERN spiral"); } }
  else if (c == "lanes") { if (mode == MODE_CLEAN) startLanes(); }
  else if (c == "bounce") { if (mode == MODE_CLEAN) startBounce(60000); }
}

bool liveOn = false;                         // "l": live sensor print
unsigned long floorLiveUntil = 0;            // "F": floor print until this time

void printMap() {
  int ci, cj; cellOf(posX, posY, ci, cj);
  Out.println("Map (10 cm squares, up = +y):  . unknown  + cleaned  # obstacle  D door strips  @ Chitti");
  for (int j = cj + 20; j >= cj - 20; j--) {
    String row;
    for (int i = ci - 20; i <= ci + 20; i++) {
      char ch = ' ';
      if (i == ci && j == cj) ch = '@';
      else if (i >= 0 && j >= 0 && i < MAP_N && j < MAP_N) { uint8_t v = gridMap[i][j]; ch = v == 1 ? '+' : (v == 2 ? '#' : (v == 3 ? 'D' : '.')); }
      row += ch;
    }
    Out.println(row);
  }
  Out.printf("cleaned %.2f m2 | door codes read: %d\n", coveredCells * 0.01, doorLogN);
  for (int k = 0; k < doorLogN; k++) Out.printf("  code %d at x=%.0f y=%.0f (%lu s)\n", doorLog[k].code, doorLog[k].x, doorLog[k].y, doorLog[k].t / 1000);
}

void printHelp() {
  Out.println("DRIVE : s start cleaning | x stop all | w fwd | z back | a left | d right | wl / wr one wheel 5 s");
  Out.println("ROOMS : rooms list | room <slot> <name> <strips>  e.g. room 1 kids 1 (hall: strips 0) | room <slot> = teach that room");
  Out.println("        spot = record next spot (entry first, then 4 corners) | spot <0-4> = redo one | where | check");
  Out.println("        export (backup text) | paste RM lines to restore | clear <slot> yes | scan = list WiFi networks");
  Out.println("FLOOR : fcal (bare floor, drives 60 cm) | ftape (sensor over tape) | strips on/off | F live 10 s | sv patch lengths | slen <min> <max>");
  Out.println("PRINT : p all sensors | l live on/off | m map | n WiFi | health");
  Out.println("TESTS : y self test (on floor) | c wheel-turn test | k drive 1 m, then K<mm> | q bump test");
  Out.println("SERVO : e<deg> point (-40..40) | v sweep on/off | sw<10-40> sweep width | t / t- centre +-5 us | trim <us> | u<us per deg>");
  Out.println("REMOTE: i remote test on/off | I learn remote buttons");
  Out.println("OTHER : reflex = bumper back-off on/off | g gyro re-zero | 1/2/3 flip left/right/gyro | b<0-100> blower | r<0-100> brushes");
  Out.println("        o clear map | B<volts> battery = meter | pin <n> wire finder | reset = restart (= EN)");
}

// a single key, optionally followed by a number: "r50", "e-40", "K985", "t-"
bool isKey(const String& w) {
  if (w.length() == 0 || !isalpha(w[0])) return false;
  for (size_t i = 1; i < w.length(); i++) { char c = w[i]; if (!(isdigit(c) || c == '-' || c == '+' || c == '.')) return false; }
  return true;
}

void serialUpdate() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  handleLine(s);
}
// one typed line, from the Serial Monitor or the phone terminal.
// Whole words first; single keys only if the line is ONE letter (+ a number). Anything else = "unknown".
void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  String w = s, rest = "";
  int sp = s.indexOf(' ');
  if (sp > 0) { w = s.substring(0, sp); rest = s.substring(sp + 1); rest.trim(); }
  String wl = w; wl.toLowerCase();

  if (wl == "reset") { stopAll("restart", MODE_IDLE); Out.println("Restarting (same as EN)... keep Chitti still"); delay(200); ESP.restart(); }
  else if (wl == "stop") command("stop");
  else if (wl == "start") command("start");
  else if (wl == "help") printHelp();
  else if (wl == "health") printHealth();
  else if (wl.startsWith("pin") && (rest.length() || wl.length() > 3)) {   // pin finder
    const int drv[] = {25, 26, 27, 33, 14, 13, 12, 16};
    int n = rest.length() ? rest.toInt() : wl.substring(3).toInt();
    bool okPin = false; for (int q : drv) if (q == n) okPin = true;
    if (!okPin) { Out.println("pin finder: use pin 25 / 26 / 27 / 33 / 14 / 13 / 12 / 16. Type reset when done."); return; }
    stopAll("pin finder", MODE_IDLE);
    for (int q : drv) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcDetach(q);
#else
      ledcDetachPin(q);
#endif
      pinMode(q, OUTPUT); digitalWrite(q, q == n ? HIGH : LOW);
    }
    pinFinder = true;
    Out.printf("PIN FINDER: D%d = 3.3 V, all other motor pins = 0 V. Probe the driver pads (black probe on GND).\n", n);
    Out.println("Type reset when finished (motors stay off until then).");
  }
  else if (wl.startsWith("sw") && isKey(wl.substring(1))) {
    int h = wl.substring(2).toInt();
    if (h >= 10 && h <= 40) { setSweep(h); saveSettings(); sweepOn = true; }
    Out.printf("turret sweep %d to %d deg (angles %d %d %d %d %d)\n", -sweepHalf, sweepHalf, sweepDeg[0], sweepDeg[1], sweepDeg[2], sweepDeg[3], sweepDeg[4]);
  }
  else if (wl == "wl") { manualDrive(SPEED_SLOW, 0, 5000); Out.println("LEFT wheel only, forward 5 s"); }
  else if (wl == "wr") { manualDrive(0, SPEED_SLOW, 5000); Out.println("RIGHT wheel only, forward 5 s"); }
  else if (wl == "trim") {
    servoTrimUs = constrain(rest.toInt(), -300, 300); sweepOn = false; fixedDeg = 0; servoTo(0); saveSettings();
    Out.printf("servo centre trim %d us (about %.1f deg). Look: is the sonar straight? v = sweep again\n", servoTrimUs, servoTrimUs / fabs(servoUsPerDeg));
  }
  else if (wl == "reflex") { reflexOn = !reflexOn; saveSettings(); Out.printf("bumper back-off outside cleaning: %s\n", reflexOn ? "ON" : "OFF"); }
  // ---- floor strips ----
  else if (wl == "strips") {
    if (!floorCalibrated()) { stripsOn = false; Out.println("strips need calibration first: fcal, then ftape"); }
    else { stripsOn = !stripsOn; saveSettings(); Out.printf("door strips %s\n", stripsOn ? "ON" : "OFF"); }
  }
  else if (wl == "fcal") startTest(T_FCAL);
  else if (wl == "ftape") startTest(T_FTAPE);
  else if (wl == "sv") { stripVerbose = !stripVerbose; Out.printf("print every tape patch: %s\n", stripVerbose ? "ON" : "off"); }
  else if (wl == "slen") {
    int a = rest.toInt(), sp2 = rest.indexOf(' '); int b = sp2 > 0 ? rest.substring(sp2 + 1).toInt() : 0;
    if (a >= 5 && b > a && b <= 300) { stripMinMm = a; stripMaxMm = b; saveSettings(); }
    Out.printf("a strip is %d..%d mm long\n", stripMinMm, stripMaxMm);
  }
  // ---- rooms ----
  else if (wl == "rooms") printRooms();
  else if (wl == "room") {
    if (!rest.length()) { Out.printf("teaching room: %s. Use room <slot> <name> <strips>\n", activeRoom >= 0 ? roomName(activeRoom) : "none"); return; }
    char buf[60]; rest.toCharArray(buf, sizeof(buf));
    char* tSlot = strtok(buf, " "); char* tName = strtok(nullptr, " "); char* tStr = strtok(nullptr, " ");
    int slot = tSlot ? atoi(tSlot) - 1 : -1;
    if (slot < 0 || slot >= MAX_ROOMS) { Out.println("slot must be 1..8"); return; }
    if (!tName) {                                     // "room 3" = teach room 3
      if (!rooms[slot].used) { Out.printf("slot %d is empty: room %d <name> <strips>\n", slot + 1, slot + 1); return; }
      activeRoom = slot; Out.printf("teaching %s now. Drive to its entry and type spot\n", roomName(slot)); return;
    }
    String nm = cleanName(tName);
    int strips = tStr ? atoi(tStr) : 0;
    if (!nm.length() || strips < 0 || strips > 6) { Out.println("name: letters/digits/-, strips: 0..6 (0 = no strips, e.g. hall)"); return; }
    if (!stripCodeFree(strips, slot)) { Out.printf("another room already has %d strips - every door needs its own number\n", strips); return; }
    bool renamed = rooms[slot].used && nm != rooms[slot].name;
    if (!rooms[slot].used || renamed) roomClear(slot);
    rooms[slot].used = 1; nm.toCharArray(rooms[slot].name, 16); rooms[slot].strips = strips;
    activeRoom = slot;
    if (roomSave(slot)) Out.printf("room %d = %s, %d strips%s. Drive to its ENTRY and type spot\n", slot + 1, rooms[slot].name, strips,
                                   renamed ? " (new name: old spots cleared)" : "");
  }
  else if (wl == "spot") {
    if (activeRoom < 0) { Out.println("first: room <slot> <name> <strips>"); return; }
    int k;
    if (rest.length()) { k = rest.toInt(); if (k < 0 || k >= MAX_SPOTS || !isdigit(rest[0])) { Out.println("spot 0 (entry) .. spot 4"); return; } }
    else { k = -1; for (int q = 0; q < MAX_SPOTS; q++) if (!rooms[activeRoom].spot[q].n) { k = q; break; }
           if (k < 0) { Out.println("all 5 spots done - use spot <0-4> to redo one"); return; } }
    startTeach(k);
  }
  else if (wl == "where") { Out.println("checking WiFi..."); requestScan(SCAN_WHERE); }
  else if (wl == "check") checkRooms();
  else if (wl == "export") exportRooms();
  else if (wl == "scan") { Out.println("scanning WiFi..."); requestScan(SCAN_SHOW); }
  else if (wl == "rm") importLine(s);
  else if (wl == "clear") {
    int slot = rest.toInt() - 1;
    if (slot < 0 || slot >= MAX_ROOMS || rest.indexOf("yes") < 0) { Out.println("to wipe a room type: clear <slot> yes"); return; }
    roomClear(slot); roomSave(slot); if (activeRoom == slot) activeRoom = -1; if (curRoom == slot) curRoom = -1;
    Out.printf("room slot %d wiped\n", slot + 1);
  }
  // ---- single keys ----
  else if (isKey(w)) {
    char k = w[0];
    if (isupper(k) && k != 'K' && k != 'B' && k != 'I' && k != 'F') k = tolower(k);   // phone capitals: R50 = r50
    String num = w.substring(1);
    if (k == 's') command("start");
    else if (k == 'x') command("stop");
    else if (k == 'w') manualDrive(SPEED_SLOW, SPEED_SLOW, 1500);
    else if (k == 'z') manualDrive(-SPEED_SLOW, -SPEED_SLOW, 1500);
    else if (k == 'a') manualDrive(-SPEED_TURN, SPEED_TURN, 1000);
    else if (k == 'd') manualDrive(SPEED_TURN, -SPEED_TURN, 1000);
    else if (k == 'p') {
      long l, r; readEnc(l, r);
      Out.printf("battery pin %.0f mV (x %.2f) | ", battReadNow() / battScale * 1000, battScale);
      Out.printf("bat %.2f V | counts L %ld R %ld | x %.0f y %.0f heading %.1f | bump L %d R %d | floor %d mV %s\n",
                 battV, l, r, posX, posY, heading, bumpL, bumpR, floorRaw, onTape ? "(TAPE)" : "");
      Out.printf("sonar mm: right %d | half-right %d | front %d | half-left %d | left %d | WiFi %d dBm | gyro %s | bumper board %s | room %s\n",
                 sonarMm[0], sonarMm[1], sonarMm[2], sonarMm[3], sonarMm[4], (int)rssiAvg, gyroOk ? "ok" : "MISSING", (pcfAddr && !bumperLost) ? "ok" : "MISSING", roomName(curRoom));
    }
    else if (k == 'l') { liveOn = !liveOn; Out.printf("live print %s\n", liveOn ? "ON (type l to stop)" : "off"); }
    else if (k == 'y') startTest(T_SELF);
    else if (k == 'c') startTest(T_TURNS);
    else if (k == 'k') startTest(T_CAL1M);
    else if (k == 'q') startTest(T_BUMP);
    else if (k == 'K') {
      float real = num.toFloat();
      if (real > 100 && real < 3000) { countsPerRev = countsPerRev * 1000.0 / real; saveSettings(); Out.printf("counts per wheel turn now %.1f\n", countsPerRev); }
      else Out.println("type K and the real mm driven, e.g. K985");
    }
    else if (k == 'B') {
      float meter = num.toFloat();
      if (meter > 6 && meter < 14) { float now = battReadNow(); if (now > 1) { battScale *= meter / now; battV = meter; saveSettings(); } }
      Out.printf("battery now %.2f V (scale %.3f)\n", battReadNow(), battScale);
    }
    else if (k == 'g') { stopAll("gyro calibration", MODE_IDLE); if (!gyroOk) gyroOk = gyroBegin(); if (gyroOk) { gyroFailRun = 0; gyroCalibrate(); } else Out.println("gyro not answering"); }
    else if (k == 'e') {
      fixedDeg = constrain(num.toInt(), -40, 40); sweepOn = false; servoTo(fixedDeg); fixedPrints = 5;
      Out.printf("servo to %+d deg (+ = left). Type v to sweep again.\n", fixedDeg);
    }
    else if (k == 'v') { sweepOn = !sweepOn; if (!sweepOn) { fixedDeg = 0; servoTo(0); } Out.printf("sweep %s (+-%d)\n", sweepOn ? "on" : "off (centre)", sweepHalf); }
    else if (k == 't') {
      servoTrimUs = constrain(servoTrimUs + (num == "-" ? -5 : 5), -300, 300); sweepOn = false; fixedDeg = 0; servoTo(0); saveSettings();
      Out.printf("servo centre trim %d us (about %.1f deg). t = +5 us, t- = -5 us\n", servoTrimUs, servoTrimUs / fabs(servoUsPerDeg));
    }
    else if (k == 'u') { float v = num.toFloat(); if (fabs(v) > 5 && fabs(v) < 20) { servoUsPerDeg = v; saveSettings(); } Out.printf("servo %.1f us per degree\n", servoUsPerDeg); }
    else if (k == 'F') { floorLiveUntil = millis() + 10000; Out.println("floor reading 5x a second for 10 s"); }
    else if (k == 'f') {
      if (floorCalibrated()) Out.printf("floor %.0f mV, tape %.0f mV, threshold %.0f mV, strips %s, strip length %d..%d mm\n", floorMean, tapeMean, floorThr, stripsOn ? "ON" : "OFF", stripMinMm, stripMaxMm);
      else Out.println("floor not calibrated: fcal (bare floor), then ftape (sensor over the tape)");
    }
    else if (k == 'n') Out.printf("WiFi %s | now %d dBm | average %.0f dBm\n", WiFi.status() == WL_CONNECTED ? WIFI_NAME : "NOT connected", rssiNow(), rssiAvg);
    else if (k == 'i') { irTest = !irTest; Out.printf("remote test %s\n", irTest ? "ON: press buttons, each press should print ONE line" : "off"); }
    else if (k == 'I') { irLearnSlot = 0; Out.printf("Learning the remote. Press the button for: %s\n", irSlotName[0]); }
    else if (k == 'm') printMap();
    else if (k == 'o') { clearMap(); doorLogN = 0; Out.println("map cleared, position reset to 0,0 heading 0"); }
    else if (k == '1') { LEFT_INVERT = !LEFT_INVERT; saveSettings(); Out.printf("left wheel direction flipped (%d)\n", LEFT_INVERT); }
    else if (k == '2') { RIGHT_INVERT = !RIGHT_INVERT; saveSettings(); Out.printf("right wheel direction flipped (%d)\n", RIGHT_INVERT); }
    else if (k == '3') { GYRO_SIGN = -GYRO_SIGN; saveSettings(); Out.printf("gyro direction flipped (%.0f)\n", GYRO_SIGN); }
    else if (k == 'b') { blowerPct = constrain(num.toInt(), 0, 100); blowerOn(blowerPct > 0); Out.printf("blower %d %% (ramps over 5 s)\n", blowerPct); }
    else if (k == 'r') { brushPct = constrain(num.toInt(), 0, 100); brushesOn(brushPct > 0); Out.printf("side brushes %d %%\n", brushPct); }
    else if (k == 'h') printHelp();
    else Out.printf("unknown key '%s' - type h for help\n", w.c_str());
  }
  else Out.printf("unknown command '%s' - type h for help\n", s.c_str());
}

// ======================================================================================
// 20. SETUP AND LOOP
// ======================================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(200);
  Out.println("\n=== Chitti v3.0 ===");
  Out.printf("Last restart: %s\n", resetText());
  loadSettings();
  roomsLoad();

  pinMode(PIN_ESC, OUTPUT); digitalWrite(PIN_ESC, LOW);           // ESC: no pulses until the blower is used
  pwmSetup(PIN_SERVO, CH_SERVO, 50, 16); servoTo(0);
  pwmSetup(PIN_PWMA, CH_LEFT, 20000, 10); pwmSetup(PIN_PWMB, CH_RIGHT, 20000, 10);
  pwmSetup(PIN_BRUSH, CH_BRUSH, 20000, 10); brushesOn(false);
  int outs[] = {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_TRIG};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  pinMode(PIN_ENC_L, INPUT); pinMode(PIN_ENC_R, INPUT);           // GPIO 34/35 have no pull-ups
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), isrR, RISING);
  pinMode(PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), isrEcho, CHANGE);
  analogSetAttenuation(ADC_11db);

  Wire.begin(PIN_SDA_GYRO, PIN_SCL_GYRO, 400000);
  Wire.setTimeOut(20);                                            // a stuck I2C bus can't freeze the loop
  gyroOk = gyroBegin();
  Out.printf("Gyro %s\n", gyroOk ? "found - keep Chitti still..." : "NOT FOUND (heading from wheels)");
  if (gyroOk) gyroCalibrate();
  bumperBegin();
  WireB.setTimeOut(20);
  IrReceiver.begin(PIN_IR, DISABLE_LED_FEEDBACK);
  Out.printf("Remote: %s\n", irProto ? "learned remote only" : "Elegoo codes (type I to learn yours)");
  clearMap();
  battV = battReadNow();
  Out.printf("Battery %.2f V\n", battV);
  Out.printf("Floor strips: %s\n", stripsOn ? "ON (calibrated)" : "OFF (calibrate: fcal, then ftape)");

  // WiFi: home WiFi first (for its signal map), plus Chitti's own WiFi "Chitti" for the phone.
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASS);
  Out.print("Home WiFi");
  unsigned long w0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - w0 < 10000) { delay(250); Out.print("."); }
  Out.println();
  if (WiFi.status() == WL_CONNECTED) {
    Out.printf("Home WiFi connected, signal %d dBm\n", WiFi.RSSI());
    WiFi.softAP("Chitti", "chitti123", WiFi.channel());
  } else {
    Out.println("Home WiFi not found - phone: use the Chitti WiFi. (Room scans still work: they hear all networks.)");
    WiFi.setAutoReconnect(false);             // no endless searching (it hides the Chitti WiFi from phones)
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP("Chitti", "chitti123", 6);
  }
  startWeb();
  printRooms();
  Out.println("Type h for help. Remote POWER = start / stop.");
  randomSeed(micros());
  watchdogStart();
}

unsigned long t20 = 0, t200 = 0, t500 = 0, t5s = 0;
void loop() {
  unsigned long loopStart = micros();
  esp_task_wdt_reset();
  if (webOn) server.handleClient();
  irUpdate();
  serialUpdate();
  sonarUpdate();
  scanUpdate();

  if (millis() - t20 >= 20) {                 // 50 times a second
    float dt = (millis() - t20) / 1000.0;
    if (dt > 0.1) dt = 0.1;                   // after a slow moment, don't make one giant step
    t20 = millis();
    gyroUpdate(dt);
    bumperRead();
    floorUpdate();
    bumperReflex();
    wheelControl(dt);
    odometryUpdate();
    blowerUpdate();

    if (mode == MODE_CLEAN) cleanUpdate();
    else if (mode == MODE_TEST) testUpdate();
    else if (mode == MODE_TEACH) teachUpdate();
    else if (mode == MODE_MANUAL) manualUpdate();
    else if (mv.type == MV_NONE && (targetL != 0 || targetR != 0)) stopWheels();   // idle = wheels still
  }
  if (millis() - t200 >= 200) {
    t200 = millis();
    if (millis() < floorLiveUntil) Out.printf("floor %d mV | %s\n", floorRaw, !stripsOn ? "(strips off)" : (onTape ? "TAPE" : "floor"));
  }
  if (millis() - t500 >= 500) {
    t500 = millis();
    batteryUpdate();
    wifiSignalUpdate();
    if (mode == MODE_CLEAN && battLowFor(BATT_CRIT_V, 5000, battCritSince)) stopAll("battery very low - everything off", MODE_ERROR);
    static unsigned long lastBattWarn = 0;
    if (mode != MODE_CLEAN && battV < BATT_LOW_V && millis() - lastBattWarn > 60000) {
      lastBattWarn = millis();
      Out.printf("note: battery reads %.2f V. Cleaning needs > %.1f V. Tests still work.\n", battV, BATT_LOW_V);
    }
    if (liveOn) {
      long l, r; readEnc(l, r);
      Out.printf("L %ld (%.0f mm/s) R %ld (%.0f mm/s) | head %.0f | bump %d%d | sonar %d %d %d %d %d | floor %d%s | WiFi %.0f | room %s\n",
                 l, measL, r, measR, wrap180(heading), bumpL, bumpR, sonarMm[0], sonarMm[1], sonarMm[2], sonarMm[3], sonarMm[4],
                 floorRaw, onTape ? " TAPE" : "", rssiAvg, roomName(curRoom));
    }
  }
  if (millis() - t5s >= 5000) {
    t5s = millis();
    loopMaxShownUs = loopMaxUs; loopMaxUs = 0;
    if (mode == MODE_CLEAN)
      Out.printf("%s | %s | room %s | bat %.2f V | x %.0f y %.0f h %.0f | cleaned %.2f m2 | front %d mm\n",
                 modeName[mode], patName[pat], roomName(curRoom), battV, posX, posY, wrap180(heading), coveredCells * 0.01, sonarFront());
  }
  unsigned long lt = micros() - loopStart;
  if (lt > loopMaxUs) loopMaxUs = lt;
}
