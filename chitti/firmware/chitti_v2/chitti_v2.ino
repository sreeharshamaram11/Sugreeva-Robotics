/*
  chitti_v2.ino  -  Chitti V6 main program, version 2.1 (4 Dec 2026: phone terminal + safe ESC start)
  Board: ESP32 30-pin (DOIT ESP32 DEVKIT V1).  Serial Monitor: 115200 baud, "Newline" line ending.

  WHAT IT DOES
    Cleaning   : spiral first, then straight back-and-forth lanes (gyro keeps them straight).
                 Boxed in -> "bounce" mode for 30 s, then lanes again.
    Sensing    : sonar on the servo sweeps -40..+40 deg from the robot's centre line, slows and turns
                 BEFORE hitting, and draws what it sees on the map; bumpers stop it at once and it
                 backs off; wheel turn sensors measure distance and catch a stuck wheel; floor sensor
                 reads paper strips (number of strips = room code).
    Knows      : position (x, y, heading) from wheel turn sensors + gyro; a 10 cm map of cleaned
                 floor, obstacles and room marks; a WiFi signal-strength map; battery voltage.
    Controls   : any IR remote (learn its buttons with Serial "I"), phone page, Serial Monitor keys.
                 PHONE: join WiFi "Chitti" (password chitti123), open http://192.168.4.1. The page has a
                 TERMINAL: same text as the Serial Monitor + a box to type the same keys. No laptop needed.
                 The remote is filtered: one press = one action, repeats / doubles / noise ignored.
    Tests      : y self test, c wheel-turn test, k 1 m test, q bump test, e servo angle test,
                 i remote test, l live sensor print, m map print, n WiFi print.
    Safety     : low battery = stop cleaning, very low = everything off; stuck 3x = stop with error.

  NOT YET (next versions): room recognition from WiFi, door finding, returning to a charging dock.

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

// types used by many functions (kept at the top so the Arduino IDE knows them before any function)
enum MoveType { MV_NONE, MV_FWD, MV_BACK, MV_TURN, MV_SPIRAL };
enum Reason { R_RUNNING, R_DONE, R_BUMP_L, R_BUMP_R, R_BUMP_BOTH, R_SONAR, R_STUCK, R_TIMEOUT };
const char* reasonName[] = {"running", "done", "bump left", "bump right", "bump both", "sonar", "stuck", "timeout"};
enum Mode { MODE_IDLE, MODE_CLEAN, MODE_MANUAL, MODE_TEST, MODE_DONE, MODE_ERROR };
const char* modeName[] = {"IDLE", "CLEANING", "MANUAL", "TEST", "DONE", "ERROR"};
enum Pattern { PAT_SPIRAL, PAT_LANES, PAT_BOUNCE };
const char* patName[] = {"spiral", "lanes", "bounce"};
enum TestKind { T_NONE, T_CAL1M, T_TURNS, T_BUMP, T_SELF };

// Everything printed goes to the USB Serial Monitor AND into a 6000-character memory,
// which the phone page shows as a live terminal (so no laptop is needed for the tests).
class TeeOut : public Print {
 public:
  static const int N = 6000;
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

// wheel turn sensor: rising edges of C1 per wheel turn. ASSUMED 700 (7 per motor turn x 100:1 gearbox).
// Check with Serial "c" (each wheel 1 turn), fine-tune with "k" (drives 1 m) then "K<real mm>".
float countsPerRev = 700.0;
float mmPerTick = 0;                   // worked out from the line above

// if a wheel or the gyro turns the wrong way, flip these (or use Serial "1" / "2" / "3")
bool LEFT_INVERT = true;               // 8 Dec: both wheels ran backward on "w" -> both flipped here
bool RIGHT_INVERT = false;             // (saved under new names, so the old saved flips are ignored)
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
int sweepHalf = 40;                    // sweep = -sweepHalf .. +sweepHalf around straight ahead (10..40, saved, Serial "sw<deg>")
int sweepDeg[SWEEP_N] = {-40, -20, 0, 20, 40};
void setSweep(int half) {              // 5 angles: right edge, half right, centre, half left, left edge
  sweepHalf = constrain(half, 10, 40);
  sweepDeg[0] = -sweepHalf; sweepDeg[1] = -sweepHalf / 2; sweepDeg[2] = 0; sweepDeg[3] = sweepHalf / 2; sweepDeg[4] = sweepHalf;
}
float servoUsPerDeg = 11.0;            // SG90: about 11 us of pulse per degree. Negative = servo mounted reversed

// battery (3 cells)
const float BATT_LOW_V = 10.8;         // finish cleaning
const float BATT_CRIT_V = 10.0;        // everything off

// blower / brushes
int blowerPct = 60;                    // 0..100, change with VOL+ / VOL-
int brushPct = 70;                     // 0..100 (if the BO motors are 6 V types, keep this <= 50)
const unsigned long CLEAN_TIME_MS = 25UL * 60UL * 1000UL;   // one cleaning run = 25 minutes

// ======================================================================================
// 2. PWM OUTPUTS (works on ESP32 board package 2.x and 3.x)
// ======================================================================================
const int CH_ESC = 0, CH_SERVO = 1, CH_LEFT = 2, CH_RIGHT = 3, CH_BRUSH = 4;   // fixed PWM channels (see pwmSetup)

// Channels are FIXED (not auto-picked): the ESP32 runs PWM channels in pairs that share one timer
// (0+1, 2+3, 4+5 ...). Both channels of a pair must use the same frequency, so:
//   0 blower + 1 servo = 50 Hz,  2 left + 3 right wheel = 20 kHz,  4 brushes = 20 kHz.
// (Auto-picking on board package 3.x put the left wheel with the servo: left wheel, blower and
//  brushes all failed - found 7 Dec.)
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

int16_t gyroRawZ() {
  Wire.beginTransmission(0x68); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(0x68, 2);
  if (Wire.available() < 2) return 0;
  return (int16_t)((Wire.read() << 8) | Wire.read());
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
  long sum = 0;
  for (int i = 0; i < 300; i++) { sum += gyroRawZ(); delay(5); }
  gyroBias = sum / 300.0;
  Out.printf("Gyro bias %.1f\n", gyroBias);
  if (fabs(gyroBias) > 400) Out.println("  WARNING: gyro bias looks wrong (Chitti moved?). Keep it still and type g");
}
void gyroUpdate(float dt) {
  if (!gyroOk) return;
  float dps = (gyroRawZ() - gyroBias) / 65.5 * GYRO_SIGN;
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
// marks the spot just in front of the robot as an obstacle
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
// ======================================================================================
#define WireB Wire1                        // the ESP32's second I2C bus
uint8_t pcfAddr = 0;
bool bumpL = false, bumpR = false;

void bumperBegin() {
  WireB.begin(PIN_SDA_BUMP, PIN_SCL_BUMP, 100000);
  const uint8_t tryAddr[] = {0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F};
  for (uint8_t a : tryAddr) {
    WireB.beginTransmission(a);
    if (WireB.endTransmission() == 0) { pcfAddr = a; break; }
  }
  if (pcfAddr) { WireB.beginTransmission(pcfAddr); WireB.write(0xFF); WireB.endTransmission(); }   // all pins = inputs
  Out.printf("Bumper board %s (0x%02X)\n", pcfAddr ? "found" : "NOT FOUND", pcfAddr);
}
void bumperRead() {
  if (!pcfAddr) return;
  WireB.requestFrom(pcfAddr, (uint8_t)1);
  if (!WireB.available()) return;
  uint8_t v = WireB.read();
  bool l = !(v & 0x01), r = !(v & 0x02);
  if (l != bumpL) Out.printf("BUMPER left %s\n", l ? "pressed" : "released");
  if (r != bumpR) Out.printf("BUMPER right %s\n", r ? "pressed" : "released");
  bumpL = l; bumpR = r;
}

// ======================================================================================
// 7. SONAR on the servo turret
//    Each step: move servo -> wait 110 ms for it to arrive -> ping -> wait 35 ms for the echo -> store.
// ======================================================================================
int sonarMm[SWEEP_N] = {2000, 2000, 2000, 2000, 2000};
int sweepIdx = 2, sweepStep = 1;
int servoTrimUs = 0;                         // centre trim, saved (Serial "t" / "t-")
bool sweepOn = true;
int fixedDeg = 0;                            // angle held when the sweep is off (Serial "e")
int fixedMm = 2000;
int fixedPrints = 0;                         // how many readings still to print for "e"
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
// draw an object seen by the sonar on the map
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
// + = more room on the left, - = more room on the right
int sonarOpenSide() { return (sonarMm[3] + sonarMm[4]) - (sonarMm[0] + sonarMm[1]); }

// ======================================================================================
// 8. FLOOR SENSOR: paper strips. Strips crossed close together = one room mark (count = code)
// ======================================================================================
float floorBase = 0;                         // average floor reading (follows slowly)
int floorRaw = 0;
int floorJump = 400;                         // mV change that counts as a strip (saved, Serial "f")
bool onStrip = false;
bool stripsOn = false;                       // room marks OFF until the strips are calibrated (Serial "strips")
int stripSeenN = 0;                          // a strip must read 3 samples in a row (60 ms): single spikes are noise
int stripCount = 0;                          // strips in the current group
float stripGroupStartDist = 0;
int roomCode = 0;                            // last mark read (1 strip = 1, 2 strips = 2, ...)
struct RoomMark { int code; float x, y; int rssi; };
const int MAX_MARKS = 20;
RoomMark marks[MAX_MARKS];
int markCount = 0;
int rssiNow();

void floorUpdate() {
  floorRaw = analogReadMilliVolts(PIN_FLOOR);
  if (floorBase == 0) floorBase = floorRaw;
  bool rawStrip = fabs(floorRaw - floorBase) > floorJump;
  if (!rawStrip) { floorBase += (floorRaw - floorBase) * 0.01; stripSeenN = 0; }   // learn the floor slowly
  else if (stripSeenN < 3) stripSeenN++;
  if (!stripsOn) { onStrip = false; stripCount = 0; return; }  // calibration later: no marks yet
  bool strip = stripSeenN >= 3;
  if (strip && !onStrip) {                                     // just arrived on a strip
    if (stripCount == 0) stripGroupStartDist = totalDist;
    stripCount++;
    Out.printf("STRIP seen (%d in this group)  floor %d mV, plain floor %.0f mV\n", stripCount, floorRaw, floorBase);
  }
  onStrip = strip;
  // 15 cm after the first strip of a group (and off the strip): the group is finished
  if (stripCount > 0 && !onStrip && totalDist - stripGroupStartDist > 150) {
    roomCode = stripCount;
    if (markCount < MAX_MARKS) { marks[markCount++] = {roomCode, posX, posY, rssiNow()}; }
    markCell(posX, posY, 3);
    Out.printf("ROOM MARK %d read at x=%.0f y=%.0f  (WiFi %d dBm)\n", roomCode, posX, posY, rssiNow());
    stripCount = 0;
  }
}

// ======================================================================================
// 9. WIFI SIGNAL STRENGTH (for room recognition later)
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
float battScale = 6.0;                       // volts per pin-volt: 10k + 2k divider = 6. Fine-tuned with "B<meter volts>" (saved)
// Average of 32 quick readings: WiFi bursts make single readings jump by up to ~1 V (seen 4 Dec).
float battReadNow() {
  uint32_t sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(PIN_BATT);
  return sum / 32.0 * battScale / 1000.0;
}
void batteryUpdate() {
  battV += (battReadNow() - battV) * 0.2;
}
// low-battery decisions only after the reading has stayed low for a while (not on one bad reading)
unsigned long battLowSince = 0, battCritSince = 0;
bool battLowFor(float limit, unsigned long ms, unsigned long& since) {
  if (battV >= limit) { since = 0; return false; }
  if (!since) since = millis();
  return millis() - since >= ms;
}
int blowerNowUs = 1000, blowerWantUs = 1000;
bool escOn = false;                          // false = ESC signal wire held LOW (no pulses yet)
unsigned long escArmUntil = 0;
// This ESC + motor only really start turning at ~17 % of the 1000-2000 us range (Sri, 4 Dec).
// So blower 1 % = 1170 us, 100 % = 2000 us: every percent you set now actually moves air.
const int ESC_START_US = 1170;
void blowerOn(bool on) { blowerWantUs = (on && blowerPct > 0) ? ESC_START_US + blowerPct * (2000 - ESC_START_US) / 100 : 1000; }
// The ESC gets no pulses until the blower is first asked to run. Then 3 s at 0 % so it arms, then the ramp.
// (Pulses arriving before the ESC has battery power can half-power it and it never starts - found 4 Dec.)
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
Reason lastHit = R_DONE;    // last bump/sonar stop (remembers which side was hit)
unsigned long stuckSince = 0;
bool ignoreSonar = false;   // bump test: drive until the bumper touches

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

  // stuck: wheels are told to move but have not moved for 1.5 s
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
      float corr = constrain(wrap180(mv.head - heading) * 4.0, -60, 60);   // keep the line straight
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
      mv.radius = 120 + done / 40.0;           // the circle slowly opens up (about 2.5 cm per turn)
      if (mv.radius > 700) { stopWheels(); mv.type = MV_NONE; return R_DONE; }
      float v = mv.speed;
      float w = v / mv.radius;                 // rad/s
      targetL = v - w * TRACK_MM / 2; targetR = v + w * TRACK_MM / 2;
      return R_RUNNING;
    }
    default: return R_DONE;
  }
}

// ======================================================================================
// 12. CLEANING PLAN
// ======================================================================================
Mode mode = MODE_IDLE;
String message = "ready";
Pattern pat = PAT_SPIRAL;
TestKind test = T_NONE;

// lanes
float laneHead = 0;        // heading of the current lane
int laneSide = 1;          // +1: next U-turn to the left, -1: to the right
int laneStage = 0;         // 0 lane, 1 back off, 2 first turn, 3 side step, 4 second turn, 5 retry
int failedSteps = 0;
// bounce
unsigned long bounceUntil = 0;
int bounceStage = 0;
int stuckCount = 0;
unsigned long cleanStart = 0;

void cleaningEquipment(bool on) { blowerOn(on); brushesOn(on); }

void startCleaning() {
  if (battV < BATT_LOW_V) { message = "battery too low to start"; Out.printf("battery too low to start cleaning (%.2f V, needs %.1f V)\n", battV, BATT_LOW_V); return; }
  test = T_NONE; ignoreSonar = false;
  mode = MODE_CLEAN; cleanStart = millis(); stuckCount = 0; failedSteps = 0;
  pat = PAT_SPIRAL; startMove(MV_SPIRAL, 0, 0, SPEED_SLOW + 20, 90000);
  cleaningEquipment(true);
  message = "cleaning: spiral";
  Out.println("START cleaning (spiral)");
}
void stopAll(const char* why, Mode m) {
  mv.type = MV_NONE; stopWheels(); cleaningEquipment(false);
  test = T_NONE; ignoreSonar = false;
  mode = m; message = why;
  Out.printf("STOP: %s\n", why);
}
void startLanes() {
  pat = PAT_LANES;
  laneHead = round(heading / 90.0) * 90.0;            // line the lanes up with the walls we started along
  startMove(MV_TURN, 0, laneHead, 0, 4000);
  laneStage = 4;                                      // after this turn, start a lane
  message = "cleaning: lanes";
  Out.println("PATTERN lanes");
}
void startBounce(unsigned long ms) {
  pat = PAT_BOUNCE; bounceUntil = millis() + ms; bounceStage = 0;
  startMove(MV_FWD, 0, heading, SPEED_CRUISE, 15000);
  message = "cleaning: bounce";
  Out.println("PATTERN bounce (boxed in)");
}

// decides the next move when the current one ends
void cleanPlan(Reason r) {
  lastReason = r;
  if (r != R_DONE) Out.printf("move ended: %s\n", reasonName[r]);
  if (r == R_STUCK) {
    stuckCount++;
    Out.printf("stuck (%d of 3)\n", stuckCount);
    if (stuckCount >= 3) { stopAll("stuck 3 times - please help me", MODE_ERROR); return; }
    startMove(MV_BACK, 80, 0, SPEED_BACK, 3000);       // back off, then bounce for a while
    pat = PAT_BOUNCE; bounceUntil = millis() + 20000; bounceStage = 1;
    return;
  }
  if (r == R_DONE || r == R_TIMEOUT) stuckCount = 0;
  bool hit = (r == R_BUMP_L || r == R_BUMP_R || r == R_BUMP_BOTH || r == R_SONAR);
  if (hit) lastHit = r;

  if (pat == PAT_SPIRAL) { startLanes(); return; }

  if (pat == PAT_BOUNCE) {
    if (millis() > bounceUntil && bounceStage == 0) { startLanes(); return; }
    if (bounceStage == 0) {                             // forward ended -> back off
      lastHit = hit ? r : R_DONE;                       // remember which side (if any) was hit
      startMove(MV_BACK, hit ? 50 : 0, 0, SPEED_BACK, 2000); bounceStage = 1; return;
    }
    if (bounceStage == 1) {                             // turn toward the open side
      int side;
      if (lastHit == R_BUMP_L) side = -1;
      else if (lastHit == R_BUMP_R) side = 1;
      else side = sonarOpenSide() >= 0 ? 1 : -1;
      float ang = 90 + random(0, 70);
      startMove(MV_TURN, 0, wrap180(heading + side * ang), 0, 5000); bounceStage = 2; return;
    }
    startMove(MV_FWD, 0, heading, SPEED_CRUISE, 15000); bounceStage = 0; return;
  }

  // PAT_LANES
  switch (laneStage) {
    case 0:   // a lane ended (wall or obstacle)
      startMove(MV_BACK, hit ? 40 : 0, 0, SPEED_BACK, 2000); laneStage = 1; break;
    case 1:   // first quarter turn
      startMove(MV_TURN, 0, wrap180(laneHead + laneSide * 90), 0, 5000); laneStage = 2; break;
    case 2:   // side step one lane width
      startMove(MV_FWD, LANE_MM, wrap180(laneHead + laneSide * 90), SPEED_SLOW, 6000); laneStage = 3; break;
    case 3: { // side step ended: was it long enough?
      float stepped = totalDist - mv.startDist;
      if (hit && stepped < LANE_MM * 0.6) failedSteps++; else failedSteps = 0;
      if (failedSteps >= 2) { failedSteps = 0; startBounce(30000); return; }   // boxed in -> bounce
      if (hit) { startMove(MV_BACK, 30, 0, SPEED_BACK, 1500); laneStage = 5; return; }
      startMove(MV_TURN, 0, wrap180(laneHead + 180), 0, 5000); laneStage = 4;
      laneHead = wrap180(laneHead + 180); laneSide = -laneSide;
      Out.println("U-turn done, next lane");
      break;
    }
    case 5:   // backed off after a blocked side step, now finish the U-turn
      startMove(MV_TURN, 0, wrap180(laneHead + 180), 0, 5000); laneStage = 4;
      laneHead = wrap180(laneHead + 180); laneSide = -laneSide;
      break;
    case 4:   // facing the new lane: go
    default:
      startMove(MV_FWD, 0, laneHead, SPEED_CRUISE, 30000); laneStage = 0; break;
  }
}

void cleanUpdate() {
  if (millis() - cleanStart > CLEAN_TIME_MS) { stopAll("finished (25 min)", MODE_DONE); return; }
  if (battLowFor(BATT_LOW_V, 10000, battLowSince)) { stopAll("battery low - please charge", MODE_DONE); return; }   // low for 10 s
  Reason r = moveUpdate();
  if (r != R_RUNNING) cleanPlan(r);
}

// manual driving (remote / phone / Serial)
unsigned long manualUntil = 0;
void manualDrive(float l, float r, unsigned long ms) {
  if (mode == MODE_CLEAN || mode == MODE_TEST) stopAll("manual", MODE_MANUAL);
  mode = MODE_MANUAL; mv.type = MV_NONE;
  targetL = l; targetR = r; manualUntil = millis() + ms;
}
void manualHold() { if (mode == MODE_MANUAL && (targetL != 0 || targetR != 0)) manualUntil = millis() + 400; }  // remote button held
void manualUpdate() {
  if (millis() > manualUntil) stopWheels();
  if ((bumpL || bumpR) && targetL + targetR > 0) stopWheels();   // no driving into things
}

// ======================================================================================
// 13. TESTS (Serial keys y, c, k, q). Each prints PASS / FAIL lines.
// ======================================================================================
int tStage = 0;
unsigned long tT0 = 0;
long tL0 = 0, tR0 = 0;
float tH0 = 0;
int tPass = 0, tFail = 0;

void report(bool ok, const String& line) { if (ok) tPass++; else tFail++; Out.println(String(ok ? "  PASS  " : "  FAIL  ") + line); }
void startTest(TestKind k) {
  if (mode == MODE_CLEAN) stopAll("test", MODE_IDLE);
  mv.type = MV_NONE; stopWheels();
  mode = MODE_TEST; test = k; tStage = 0; tT0 = millis(); tPass = tFail = 0;
}
void endTest() {
  mv.type = MV_NONE; stopWheels(); brushesOn(false);
  ignoreSonar = false; test = T_NONE; mode = MODE_IDLE; message = "test finished";
}
void testMark() { readEnc(tL0, tR0); tH0 = heading; tT0 = millis(); }

void testUpdate() {
  unsigned long el = millis() - tT0;
  long l, r; readEnc(l, r);
  long dl = l - tL0, dr = r - tR0;

  switch (test) {
    // ---- k: drive 1 m, compare both wheel counts with what 1 m should give ----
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

    // ---- c: each wheel exactly one turn by its counter (put a tape mark on each tyre) ----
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
          Out.println("  LOOK: did each tape mark stop where it started? If each wheel turned more or less than");
          Out.println("  one turn, counts per turn is wrong - fine-tune with k / K.");
          Out.printf("Wheel-turn test: %d pass, %d fail\n", tPass, tFail);
          endTest();
        }
        return;
      }
      return;
    }

    // ---- q: drive slowly until a bumper touches, back off 10 cm, turn 90 away from the hit side ----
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
        int side = (lastHit == R_BUMP_L) ? -1 : 1;           // hit on the left -> turn right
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

    // ---- y: self test. Needs the robot ON THE FLOOR with 50 cm free in front. ----
    case T_SELF: {
      if (tStage == 0) {
        Out.println("=== SELF TEST ===");
        report(gyroOk, "gyro found");
        report(pcfAddr != 0, "bumper board found");
        report(pcfAddr && !bumpL && !bumpR, "bumpers not stuck pressed");
        report(battV > 10.5 && battV < 12.9, String("battery in range (") + String(battV, 2) + " V)");
        report(WiFi.status() == WL_CONNECTED, String("WiFi connected (") + rssiNow() + " dBm)");
        bool echo = false; for (int i = 0; i < SWEEP_N; i++) if (sonarMm[i] < 2000) echo = true;
        report(echo, "sonar hears echoes (needs a wall or object within 2 m)");
        report(floorRaw > 50 && floorRaw < 3200, String("floor sensor reading sensible (") + floorRaw + " mV)");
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
    default: endTest(); return;
  }
}

// ======================================================================================
// 14. IR REMOTE - filtered so one press = one action
//     Ignored: noise, broken signals, other remotes, repeat codes, and the same button again
//     within 350 ms (many LED remotes send each press 2-3 times).
// ======================================================================================
enum { S_POWER, S_OK, S_UP, S_DOWN, S_LEFT, S_RIGHT, S_VOLUP, S_VOLDN, S_1, S_2, S_3, IR_SLOTS };
const char* irSlotName[IR_SLOTS] = {"POWER (start / stop)", "OK (stop)", "UP (forward)", "DOWN (back)", "LEFT (turn left)",
                                    "RIGHT (turn right)", "VOL+ (blower up)", "VOL- (blower down)", "1 (spiral)", "2 (lanes)", "3 (bounce)"};
uint16_t irCode[IR_SLOTS] = {0x45, 0x40, 0x09, 0x07, 0x44, 0x43, 0x46, 0x15, 0x0C, 0x18, 0x5E};   // Elegoo remote
uint16_t irAddr = 0;            // remote's address (learned)
uint8_t irProto = 0;            // remote's protocol (learned). 0 = not learned: accept any remote
uint16_t irNew[IR_SLOTS];
uint16_t irNewAddr = 0; uint8_t irNewProto = 0;
int irLearnSlot = -1;           // >= 0 while learning
bool irTest = false;            // Serial "i": print every press and every ignored signal
uint16_t lastIrCmd = 0xFFFF;
unsigned long lastIrT = 0;
long irAccepted = 0, irIgnored = 0;
const unsigned long IR_SAME_GAP_MS = 350;

void command(const String& c);
void saveSettings();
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
    lastIrT = now;                                           // button still held / sent twice
    if (irLearnSlot < 0 && isArrow(irSlotOf(d.command))) manualHold();   // holding an arrow keeps driving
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
// 15. SAVED SETTINGS (kept after power off)
// ======================================================================================
Preferences prefs;
void loadSettings() {
  prefs.begin("chitti", true);
  countsPerRev = prefs.getFloat("cpr", countsPerRev);
  servoTrimUs = prefs.getInt("trim", 0);
  servoUsPerDeg = prefs.getFloat("spd", servoUsPerDeg);
  floorJump = prefs.getInt("fjump", floorJump);
  LEFT_INVERT = prefs.getBool("invL2", LEFT_INVERT);
  RIGHT_INVERT = prefs.getBool("invR2", RIGHT_INVERT);
  GYRO_SIGN = prefs.getFloat("gsign", GYRO_SIGN);
  setSweep(prefs.getInt("swh", 40));
  battScale = prefs.getFloat("bscale", battScale);
  if (prefs.isKey("irc")) {
    prefs.getBytes("irc", irCode, sizeof(irCode));
    irAddr = prefs.getUShort("irad", 0); irProto = prefs.getUChar("irpr", 0);
  }
  prefs.end();
  mmPerTick = PI * WHEEL_DIA_MM / countsPerRev;
}
void saveSettings() {
  prefs.begin("chitti", false);
  prefs.putFloat("cpr", countsPerRev); prefs.putInt("trim", servoTrimUs); prefs.putFloat("spd", servoUsPerDeg);
  prefs.putInt("fjump", floorJump);
  prefs.putBool("invL2", LEFT_INVERT); prefs.putBool("invR2", RIGHT_INVERT); prefs.putFloat("gsign", GYRO_SIGN); prefs.putFloat("bscale", battScale); prefs.putInt("swh", sweepHalf);
  if (irProto != 0) { prefs.putBytes("irc", irCode, sizeof(irCode)); prefs.putUShort("irad", irAddr); prefs.putUChar("irpr", irProto); }
  prefs.end();
  mmPerTick = PI * WHEEL_DIA_MM / countsPerRev;
  Out.println("settings saved");
}

// ======================================================================================
// 16. PHONE PAGE
// ======================================================================================
WebServer server(80);
bool webOn = false;

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Chitti</title><style>body{font-family:sans-serif;text-align:center;margin:8px}
button{font-size:18px;margin:4px;padding:12px 16px;border-radius:10px;border:0;background:#1f5fa8;color:#fff}
.r{background:#d22}.g{background:#2a2}#s{font-size:15px;text-align:left;display:inline-block}
canvas{border:1px solid #888;width:90vw;max-width:450px;image-rendering:pixelated}</style></head><body>
<h2>Chitti</h2><div id='s'>...</div><br>
<button class='g' onclick="c('start')">START</button><button class='r' onclick="c('stop')">STOP</button><br>
<button onclick="c('f')">&#9650;</button><br><button onclick="c('l')">&#9664;</button><button onclick="c('b')">&#9660;</button><button onclick="c('r')">&#9654;</button><br>
<button onclick="c('up')">blower +</button><button onclick="c('dn')">blower -</button><br>
<button onclick="w=!w;m()" id='mb'>show WiFi map</button><br>
<canvas id='m' width='90' height='90'></canvas><p id='lg'></p>
<h3>Terminal</h3>
<div>
<button onclick="k('h')">h help</button><button onclick="k('p')">p sensors</button><button onclick="k('l')">l live</button><button onclick="k('m')">m map</button><br>
<button onclick="k('y')">y self test</button><button onclick="k('c')">c wheel turns</button><button onclick="k('k')">k 1 m</button><button onclick="k('q')">q bump</button><br>
<button class='r' onclick="k('x')">x STOP ALL</button><button onclick="if(confirm('Restart the ESP32?'))k('reset')">restart ESP32</button></div>
<pre id='t' style='text-align:left;background:#111;color:#0f0;font:12px monospace;padding:6px;height:40vh;overflow-y:auto;white-space:pre-wrap'></pre>
<input id='in' placeholder='type a key, e.g. e40 or r50' autocapitalize='off' autocorrect='off' autocomplete='off' spellcheck='false' style='font-size:18px;width:60%' onkeydown="if(event.key=='Enter')sendL()"><button onclick='sendL()'>Send</button>
<script>
var w=false;
function c(x){fetch('/cmd?c='+x)}
function s(){fetch('/state').then(r=>r.json()).then(d=>{document.getElementById('s').innerHTML=
'Mode: <b>'+d.mode+'</b> ('+d.msg+')<br>Pattern: '+d.pat+'<br>Battery: <b>'+d.bat+' V</b><br>Position: x '+d.x+' y '+d.y+' mm, heading '+d.h+'&deg;<br>'+
'Cleaned: '+d.cov+' m&sup2;, driven '+d.dist+' m<br>Sonar (R..L): '+d.son+' mm<br>Bumpers L/R: '+d.bl+'/'+d.br+'<br>Floor: '+d.fl+' mV, last room mark: '+d.room+'<br>WiFi: '+d.rssi+' dBm<br>Blower '+d.blow+' %'});}
function m(){document.getElementById('mb').innerText=w?'show cleaning map':'show WiFi map';
document.getElementById('lg').innerText=w?'red = weak WiFi, green = strong, grey = not measured':'green = cleaned, red = obstacle, purple = room mark, blue = Chitti';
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
  j += ",\"fl\":" + String(floorRaw) + ",\"room\":" + String(roomCode) + ",\"rssi\":" + String((int)rssiAvg);
  j += ",\"blow\":" + String(blowerPct) + "}";
  server.send(200, "application/json", j);
}
String robotCell() {
  int i, j; cellOf(posX, posY, i, j);
  return "|" + String(i) + "," + String(j);
}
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
// 17. COMMANDS (phone, remote and Serial all end up here)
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

// ASCII map around the robot (Serial "m")
void printMap() {
  int ci, cj; cellOf(posX, posY, ci, cj);
  Out.println("Map (10 cm squares, up = +y):  . unknown  + cleaned  # obstacle  R room mark  @ Chitti");
  for (int j = cj + 20; j >= cj - 20; j--) {
    String row;
    for (int i = ci - 20; i <= ci + 20; i++) {
      char ch = ' ';
      if (i == ci && j == cj) ch = '@';
      else if (i >= 0 && j >= 0 && i < MAP_N && j < MAP_N) { uint8_t v = gridMap[i][j]; ch = v == 1 ? '+' : (v == 2 ? '#' : (v == 3 ? 'R' : '.')); }
      row += ch;
    }
    Out.println(row);
  }
  Out.printf("cleaned %.2f m2 | room marks: %d\n", coveredCells * 0.01, markCount);
  for (int k = 0; k < markCount; k++) Out.printf("  mark %d at x=%.0f y=%.0f, WiFi %d dBm\n", marks[k].code, marks[k].x, marks[k].y, marks[k].rssi);
}

// Serial keys - testing and calibration
bool liveOn = false;
unsigned long floorLiveUntil = 0;
void serialUpdate() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  handleLine(s);
}
// one typed line, from the Serial Monitor or the phone terminal
void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  char k = s[0];
  if (s == "reset" || s == "RESET") { stopAll("restart", MODE_IDLE); Out.println("Restarting (same as EN)... keep Chitti still"); delay(200); ESP.restart(); }
  else if (s.startsWith("pin")) {           // pin finder: "pin 26" = only D26 at 3.3 V, all other motor pins 0 V
    const int drv[] = {25, 26, 27, 33, 14, 13, 12, 16};
    int n = s.substring(3).toInt();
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
    Out.println("The pad that reads 3.3 V is where this wire lands. Type reset when finished (motors stay off until then).");
  }
  else if (s.startsWith("sw")) {             // sw30 = sweep -30..+30 around straight ahead
    int h = s.substring(2).toInt();
    if (h >= 10 && h <= 40) { setSweep(h); saveSettings(); sweepOn = true; }
    Out.printf("turret sweep %d to %d deg (angles %d %d %d %d %d)\n", -sweepHalf, sweepHalf, sweepDeg[0], sweepDeg[1], sweepDeg[2], sweepDeg[3], sweepDeg[4]);
  }
  else if (s == "strips") { stripsOn = !stripsOn; Out.printf("room-mark strips %s\n", stripsOn ? "ON" : "OFF (floor still read, no marks)"); }
  else if (s == "wl") { manualDrive(SPEED_SLOW, 0, 5000); Out.println("LEFT wheel only, forward 5 s (measure AO1-AO2 now)"); }
  else if (s == "wr") { manualDrive(0, SPEED_SLOW, 5000); Out.println("RIGHT wheel only, forward 5 s (measure BO1-BO2 now)"); }
  else if (k == 's') command("start");
  else if (k == 'x') command("stop");
  else if (k == 'w') manualDrive(SPEED_SLOW, SPEED_SLOW, 1500);
  else if (k == 'z') manualDrive(-SPEED_SLOW, -SPEED_SLOW, 1500);
  else if (k == 'a') manualDrive(-SPEED_TURN, SPEED_TURN, 1000);
  else if (k == 'd') manualDrive(SPEED_TURN, -SPEED_TURN, 1000);
  else if (k == 'p') {
    long l, r; readEnc(l, r);
    Out.printf("battery pin %.0f mV (x %.2f) | ", battReadNow() / battScale * 1000, battScale);
    Out.printf("bat %.2f V | counts L %ld R %ld | x %.0f y %.0f heading %.1f | bump L %d R %d | floor %d mV (plain %.0f)\n",
                  battV, l, r, posX, posY, heading, bumpL, bumpR, floorRaw, floorBase);
    Out.printf("sonar mm: right40 %d | right20 %d | front %d | left20 %d | left40 %d | WiFi %d dBm | gyro %s | bumper board %s | remote presses %ld, ignored %ld\n",
                  sonarMm[0], sonarMm[1], sonarMm[2], sonarMm[3], sonarMm[4], (int)rssiAvg, gyroOk ? "ok" : "MISSING", pcfAddr ? "ok" : "MISSING", irAccepted, irIgnored);
  }
  else if (k == 'l') { liveOn = !liveOn; Out.printf("live print %s\n", liveOn ? "ON (type l to stop)" : "off"); }
  else if (k == 'y') startTest(T_SELF);
  else if (k == 'c') startTest(T_TURNS);
  else if (k == 'k') startTest(T_CAL1M);
  else if (k == 'q') startTest(T_BUMP);
  else if (k == 'K') {
    float real = s.substring(1).toFloat();
    if (real > 100) { countsPerRev = countsPerRev * 1000.0 / real; saveSettings(); Out.printf("counts per wheel turn now %.1f\n", countsPerRev); }
  }
  else if (k == 'B') {                       // B<multimeter volts>: match Chitti's battery reading to the meter
    float meter = s.substring(1).toFloat();
    if (meter > 6 && meter < 14) { float now = battReadNow(); if (now > 1) { battScale *= meter / now; battV = meter; saveSettings(); } }
    Out.printf("battery now %.2f V (scale %.3f)\n", battReadNow(), battScale);
  }
  else if (k == 'g') { stopAll("gyro calibration", MODE_IDLE); gyroCalibrate(); }
  else if (k == 'e') {                       // e<deg>: point the sonar at an angle and print 5 readings
    fixedDeg = constrain(s.substring(1).toInt(), -40, 40); sweepOn = false; servoTo(fixedDeg); fixedPrints = 5;
    Out.printf("servo to %+d deg (+ = left). Type v to sweep again.\n", fixedDeg);
  }
  else if (k == 'v') { sweepOn = !sweepOn; if (!sweepOn) { fixedDeg = 0; servoTo(0); } Out.printf("sweep %s (+-%d)\n", sweepOn ? "on" : "off (centre)", sweepHalf); }
  else if (k == 't') { servoTrimUs += (s.length() > 1 && s[1] == '-') ? -10 : 10; sweepOn = false; fixedDeg = 0; servoTo(0); saveSettings(); Out.printf("servo centre trim %d us\n", servoTrimUs); }
  else if (k == 'u') { float v = s.substring(1).toFloat(); if (fabs(v) > 5 && fabs(v) < 20) { servoUsPerDeg = v; saveSettings(); } Out.printf("servo %.1f us per degree\n", servoUsPerDeg); }
  else if (k == 'f') { int v = s.substring(1).toInt(); if (v > 50) { floorJump = v; saveSettings(); } Out.printf("strip threshold %d mV (floor now %d, plain %.0f)\n", floorJump, floorRaw, floorBase); }
  else if (k == 'F') { floorLiveUntil = millis() + 10000; Out.println("floor reading 5x a second for 10 s"); }
  else if (k == 'n') Out.printf("WiFi %s | now %d dBm | average %.0f dBm\n", WiFi.status() == WL_CONNECTED ? WIFI_NAME : "NOT connected", rssiNow(), rssiAvg);
  else if (k == 'i') { irTest = !irTest; Out.printf("remote test %s\n", irTest ? "ON: press buttons, each press should print ONE line" : "off"); }
  else if (k == 'I') { irLearnSlot = 0; Out.printf("Learning the remote. Press the button for: %s\n", irSlotName[0]); }
  else if (k == 'm') printMap();
  else if (k == 'o') { clearMap(); markCount = 0; Out.println("map cleared, position reset to 0,0 heading 0"); }
  else if (k == '1') { LEFT_INVERT = !LEFT_INVERT; saveSettings(); Out.printf("left wheel direction flipped (%d)\n", LEFT_INVERT); }
  else if (k == '2') { RIGHT_INVERT = !RIGHT_INVERT; saveSettings(); Out.printf("right wheel direction flipped (%d)\n", RIGHT_INVERT); }
  else if (k == '3') { GYRO_SIGN = -GYRO_SIGN; saveSettings(); Out.printf("gyro direction flipped (%.0f)\n", GYRO_SIGN); }
  else if (k == 'b') { blowerPct = constrain(s.substring(1).toInt(), 0, 100); blowerOn(blowerPct > 0); Out.printf("blower %d %% (ramps over 5 s)\n", blowerPct); }
  else if (k == 'r') { brushPct = constrain(s.substring(1).toInt(), 0, 100); brushesOn(brushPct > 0); Out.printf("side brushes %d %%\n", brushPct); }
  else if (k == 'h') {
    Out.println("DRIVE : s start cleaning | x stop all | w fwd | z back | a left | d right | wl / wr one wheel 5 s");
    Out.println("WIRES : pin 25 (or 26 27 33 14 13 12 16) = only that ESP32 pin at 3.3 V, to find where its wire lands. reset when done");
    Out.println("PRINT : p all sensors | l live on/off | m map | n WiFi | F floor live 10 s");
    Out.println("TESTS : y self test (on floor) | c wheel-turn test | k drive 1 m, then K<mm> | q bump test");
    Out.println("SERVO : e<deg> point (-40..40) | v sweep on/off | sw<10-40> sweep width | t / t- centre trim | u<us per deg>");
    Out.println("FLOOR : strips = room marks on/off (OFF until calibrated) | F floor live | f<mV> threshold");
    Out.println("REMOTE: i remote test on/off | I learn remote buttons");
    Out.println("PHONE : the same keys work in the phone page Terminal box");
    Out.println("OTHER : f<mV> strip threshold | g gyro re-zero | 1/2/3 flip left/right/gyro | b<0-100> blower | r<0-100> brushes | o clear map | reset = restart (= EN) | B<volts> battery = meter");
  }
}

// ======================================================================================
// 18. SETUP AND LOOP
// ======================================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(200);
  Out.println("\n=== Chitti v2.1 ===");
  loadSettings();

  // blower signal held LOW (see blowerUpdate), servo centred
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
  gyroOk = gyroBegin();
  Out.printf("Gyro %s\n", gyroOk ? "found - keep Chitti still..." : "NOT FOUND (heading from wheels)");
  if (gyroOk) gyroCalibrate();
  bumperBegin();
  IrReceiver.begin(PIN_IR, DISABLE_LED_FEEDBACK);
  Out.printf("Remote: %s\n", irProto ? "learned remote only" : "Elegoo codes (type I to learn yours)");
  clearMap();
  battV = battReadNow();
  Out.printf("Battery %.2f V\n", battV);

  // WiFi: try the home WiFi first (its signal strength is what Chitti measures and maps).
  // Then Chitti's own WiFi "Chitti" for the phone. If the home WiFi is found, both run on its channel;
  // if not, only "Chitti" runs (no endless searching - that hides the Chitti network from phones).
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.begin(WIFI_NAME, WIFI_PASS);
  Out.print("Home WiFi");
  unsigned long w0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - w0 < 10000) { delay(250); Out.print("."); }
  Out.println();
  if (WiFi.status() == WL_CONNECTED) {
    Out.printf("Home WiFi connected, signal %d dBm\n", WiFi.RSSI());
    WiFi.softAP("Chitti", "chitti123", WiFi.channel());
  } else {
    Out.println("Home WiFi not found - WiFi signal readings will be 0. Phone: use the Chitti WiFi.");
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Chitti", "chitti123", 6);
  }
  startWeb();
  Out.println("Type h for the Serial keys. Remote POWER = start / stop.");
  randomSeed(micros());
}

unsigned long t20 = 0, t200 = 0, t500 = 0, t5s = 0;
void loop() {
  if (webOn) server.handleClient();
  irUpdate();
  serialUpdate();
  sonarUpdate();

  if (millis() - t20 >= 20) {                 // 50 times a second
    float dt = (millis() - t20) / 1000.0;
    t20 = millis();
    gyroUpdate(dt);
    bumperRead();
    floorUpdate();
    wheelControl(dt);
    odometryUpdate();
    blowerUpdate();

    if (mode == MODE_CLEAN) cleanUpdate();
    else if (mode == MODE_TEST) testUpdate();
    else if (mode == MODE_MANUAL) manualUpdate();
  }
  if (millis() - t200 >= 200) {
    t200 = millis();
    if (millis() < floorLiveUntil) Out.printf("floor %d mV | plain floor %.0f | %s\n", floorRaw, floorBase, onStrip ? "STRIP" : "floor");
  }
  if (millis() - t500 >= 500) {
    t500 = millis();
    batteryUpdate();
    wifiSignalUpdate();
    // Battery protection acts only while CLEANING (blower + motors at full load). During tests it only warns,
    // so a doubtful reading can't block the tests. The BMS still cuts the pack itself if a cell gets too low.
    if (mode == MODE_CLEAN && battLowFor(BATT_CRIT_V, 5000, battCritSince)) stopAll("battery very low - everything off", MODE_ERROR);
    static unsigned long lastBattWarn = 0;
    if (mode != MODE_CLEAN && battV < BATT_LOW_V && millis() - lastBattWarn > 60000) {
      lastBattWarn = millis();
      Out.printf("note: battery reads %.2f V (pin %.0f mV). Cleaning needs > %.1f V. Tests still work.\n", battV, battV / battScale * 1000, BATT_LOW_V);
    }
    if (liveOn) {
      long l, r; readEnc(l, r);
      Out.printf("L %ld (%.0f mm/s) R %ld (%.0f mm/s) | head %.0f | bump %d%d | sonar %d %d %d %d %d | floor %d | WiFi %.0f\n",
                    l, measL, r, measR, wrap180(heading), bumpL, bumpR, sonarMm[0], sonarMm[1], sonarMm[2], sonarMm[3], sonarMm[4], floorRaw, rssiAvg);
    }
  }
  if (mode == MODE_CLEAN && millis() - t5s >= 5000) {
    t5s = millis();
    Out.printf("%s | %s | bat %.2f V | x %.0f y %.0f h %.0f | cleaned %.2f m2 | front %d mm | WiFi %.0f dBm\n",
                  modeName[mode], patName[pat], battV, posX, posY, wrap180(heading), coveredCells * 0.01, sonarFront(), rssiAvg);
  }
}
