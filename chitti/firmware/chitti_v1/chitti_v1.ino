/*
  chitti_v1.ino  -  Chitti V6 main program, version 1 (3 Dec 2026)
  Board: ESP32 30-pin (DOIT ESP32 DEVKIT V1).  Serial Monitor: 115200 baud.

  WHAT VERSION 1 DOES
    Cleaning   : start with a spiral, then sweeps the room in straight back-and-forth lanes
                 (gyro keeps the lanes straight). When it gets boxed in it switches to
                 "bounce" mode for 30 s, then goes back to lanes.
    Sensing    : sonar on the servo sweeps -45..+45 deg in front and slows / turns BEFORE hitting;
                 both bumpers stop it instantly; wheel turn sensors catch a stuck wheel;
                 floor sensor reads paper strips (counts stripes = room code, logged with position).
    Knows      : its position (x, y, heading) from the wheel turn sensors + gyro, a 10 cm coverage map,
                 battery voltage, WiFi signal strength (logged for later room recognition).
    Controls   : Elegoo IR remote, phone page (map + buttons), Serial Monitor keys.
    Safety     : low battery = stop cleaning, very low = everything off; stuck 3x = stop with error.

  NOT YET (later versions): room recognition from WiFi, door finding, returning to a charging dock.

  LIBRARIES (Arduino IDE > Library Manager):  "IRremote" by Armin Joachimsmeyer, version 4.4 or newer.
  Everything else is built into the ESP32 board package (2.x or 3.x both work).

  PINS (from the wiring book)
    Wheel driver : D25 PWMA, D26 AIN1, D27 AIN2 (left wheel)   D33 PWMB, D14 BIN1, D13 BIN2 (right wheel)
    Brush driver : D12 PWMA (both brushes, one speed)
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
enum Mode { MODE_IDLE, MODE_CLEAN, MODE_MANUAL, MODE_DONE, MODE_ERROR };
const char* modeName[] = {"IDLE", "CLEANING", "MANUAL", "DONE", "ERROR"};
enum Pattern { PAT_SPIRAL, PAT_LANES, PAT_BOUNCE };
const char* patName[] = {"spiral", "lanes", "bounce"};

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

// wheel turn sensor: rising edges of C1 per wheel turn. ASSUMED 700 (7 per motor turn x 100:1 gearbox).
// Calibrate with Serial "k" (drives 1 m) then "K<real mm>" - the result is saved in the ESP32.
float countsPerRev = 700.0;
float mmPerTick = 0;                   // worked out from the line above

// if a wheel or the gyro turns the wrong way, flip these (or use Serial "1" / "2" / "3")
bool LEFT_INVERT = false;
bool RIGHT_INVERT = true;              // the right motor is mirrored, so forward is the other way
float GYRO_SIGN = 1.0;                 // +1: turning left = heading goes up

// speeds (mm/s)
const float SPEED_CRUISE = 170;
const float SPEED_SLOW = 90;
const float SPEED_TURN = 80;           // each wheel, when turning on the spot
const float SPEED_BACK = 100;

// sonar distances (mm)
const int SONAR_SLOW_MM = 300;         // something this close in front: slow down
const int SONAR_STOP_MM = 130;         // this close: treat it like a bump (turn before touching)

// battery (3 cells)
const float BATT_LOW_V = 10.8;         // finish cleaning
const float BATT_CRIT_V = 10.0;        // everything off

// blower / brushes
int blowerPct = 60;                    // 0..100, change with VOL+ / VOL-
int brushPct = 70;                     // 0..100 (if the BO motors are 6 V types, keep this <= 50)
const unsigned long CLEAN_TIME_MS = 25UL * 60UL * 1000UL;   // one cleaning run = 25 minutes

// IR remote codes (Elegoo remote, measured on the Mapper)
const uint8_t IR_POWER = 0x45, IR_VOLUP = 0x46, IR_VOLDN = 0x15;
const uint8_t IR_UP = 0x09, IR_DOWN = 0x07, IR_LEFT = 0x44, IR_RIGHT = 0x43, IR_OK = 0x40;
const uint8_t IR_1 = 0x0C, IR_2 = 0x18, IR_3 = 0x5E;

// ======================================================================================
// 2. PWM OUTPUTS (works on ESP32 board package 2.x and 3.x)
// ======================================================================================
// channel numbers are only used by the 2.x package
const int CH_ESC = 0, CH_SERVO = 1, CH_LEFT = 2, CH_RIGHT = 3, CH_BRUSH = 4;

void pwmSetup(int pin, int ch, int freq, int bits) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, freq, bits);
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
void IRAM_ATTR isrL() { encL += dirL; }
void IRAM_ATTR isrR() { encR += dirR; }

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

// called every 20 ms: measure speed, adjust PWM
void wheelControl(float dt) {
  noInterrupts(); long l = encL, r = encR; interrupts();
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
  Serial.printf("Gyro bias %.1f\n", gyroBias);
}
void gyroUpdate(float dt) {
  if (!gyroOk) return;
  float dps = (gyroRawZ() - gyroBias) / 65.5 * GYRO_SIGN;
  if (fabs(dps) < 0.3) dps = 0;            // ignore tiny drift when standing
  heading += dps * dt;
}
float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

// ======================================================================================
// 5. POSITION (odometry) + 10 cm coverage map
// ======================================================================================
float posX = 0, posY = 0;                  // mm, start point = (0,0), start heading = +x
long odoLastL = 0, odoLastR = 0;
float totalDist = 0;                        // mm driven (forward and back)

const int MAP_N = 90;                       // 90 x 90 cells of 10 cm = 9 m x 9 m, start in the middle
const int MAP_CELL = 100;
uint8_t gridMap[MAP_N][MAP_N];              // 0 unknown, 1 cleaned, 2 obstacle
int coveredCells = 0;

void markCell(float x, float y, uint8_t v) {
  int i = (int)floor(x / MAP_CELL) + MAP_N / 2, j = (int)floor(y / MAP_CELL) + MAP_N / 2;
  if (i < 0 || j < 0 || i >= MAP_N || j >= MAP_N) return;
  if (v == 1 && gridMap[i][j] == 0) { gridMap[i][j] = 1; coveredCells++; }
  if (v == 2) gridMap[i][j] = 2;
}
void odometryUpdate() {
  noInterrupts(); long l = encL, r = encR; interrupts();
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
  Serial.printf("Bumper board %s (0x%02X)\n", pcfAddr ? "found" : "NOT FOUND", pcfAddr);
}
void bumperRead() {
  if (!pcfAddr) return;
  WireB.requestFrom(pcfAddr, (uint8_t)1);
  if (!WireB.available()) return;
  uint8_t v = WireB.read();
  bumpL = !(v & 0x01);
  bumpR = !(v & 0x02);
}

// ======================================================================================
// 7. SONAR on the servo turret: sweeps 5 angles, keeps the last distance of each
// ======================================================================================
const int SWEEP_N = 5;
const int sweepDeg[SWEEP_N] = {-45, -22, 0, 22, 45};    // + = left
int sonarMm[SWEEP_N] = {2000, 2000, 2000, 2000, 2000};
int sweepIdx = 2, sweepStep = 1;
int servoTrimUs = 0;                         // centre trim, saved (Serial "t+" / "t-")
unsigned long sweepT = 0;
bool sweepOn = true;
volatile unsigned long echoStart = 0, echoLen = 0;
volatile bool echoDone = false;

void IRAM_ATTR isrEcho() {
  if (digitalRead(PIN_ECHO)) echoStart = micros();
  else { echoLen = micros() - echoStart; echoDone = true; }
}
void servoTo(int deg) { pulseUs(PIN_SERVO, CH_SERVO, 1500 + servoTrimUs + (int)(deg * 10.5)); }
void sonarPing() {
  echoDone = false;
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
}
// every 140 ms: read the last echo, move to the next angle, ping
void sonarUpdate() {
  if (!sweepOn || millis() - sweepT < 140) return;
  sweepT = millis();
  sonarMm[sweepIdx] = echoDone ? constrain((int)(echoLen * 0.1715), 20, 2000) : 2000;   // no echo = far
  sweepIdx += sweepStep;
  if (sweepIdx >= SWEEP_N - 1 || sweepIdx <= 0) sweepStep = -sweepStep;
  servoTo(sweepDeg[sweepIdx]);
  sonarPing();                               // the echo is caught by isrEcho, read next time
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
int stripCount = 0;                          // strips in the current group
float stripGroupStartDist = 0;
int roomCode = 0;                            // last mark read (1 strip = 1, 2 strips = 2, ...)
float markX = 0, markY = 0;                  // where it was read

void floorUpdate() {
  floorRaw = analogReadMilliVolts(PIN_FLOOR);
  if (floorBase == 0) floorBase = floorRaw;
  bool strip = fabs(floorRaw - floorBase) > floorJump;
  if (!strip) floorBase += (floorRaw - floorBase) * 0.01;      // learn the floor slowly
  if (strip && !onStrip) {                                     // just arrived on a strip
    if (stripCount == 0) stripGroupStartDist = totalDist;
    stripCount++;
  }
  onStrip = strip;
  // 15 cm after the first strip of a group (and off the strip): the group is finished
  if (stripCount > 0 && !onStrip && totalDist - stripGroupStartDist > 150) {
    roomCode = stripCount; markX = posX; markY = posY;
    Serial.printf("ROOM MARK %d read at x=%.0f y=%.0f  (WiFi %d dBm)\n", roomCode, posX, posY, WiFi.RSSI());
    stripCount = 0;
  }
}

// ======================================================================================
// 9. BATTERY, BLOWER, BRUSHES
// ======================================================================================
float battV = 12.0;
void batteryUpdate() {
  float v = analogReadMilliVolts(PIN_BATT) * 6.0 / 1000.0;     // 10k + 2k divider
  battV += (v - battV) * 0.1;
}
int blowerNowUs = 1000, blowerWantUs = 1000;
void blowerOn(bool on) { blowerWantUs = on ? 1000 + blowerPct * 10 : 1000; }
void blowerUpdate() {                        // every 20 ms, 4 us steps = 0..100 % in 5 s
  if (blowerNowUs < blowerWantUs) blowerNowUs = min(blowerNowUs + 4, blowerWantUs);
  else if (blowerNowUs > blowerWantUs) blowerNowUs = max(blowerNowUs - 4, blowerWantUs);
  pulseUs(PIN_ESC, CH_ESC, blowerNowUs);
}
void brushesOn(bool on) { pwmWrite(PIN_BRUSH, CH_BRUSH, on ? brushPct * 1023 / 100 : 0); }

// ======================================================================================
// 10. MOVES: one small motion at a time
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

  if (forwardish && (bumpL || bumpR)) { stopWheels(); markObstacleAhead(160); return bumpL && bumpR ? R_BUMP_BOTH : (bumpL ? R_BUMP_L : R_BUMP_R); }
  if (forwardish && sonarFront() < SONAR_STOP_MM) { stopWheels(); markObstacleAhead(sonarFront() + 130); return R_SONAR; }
  if (el > mv.tmax) { stopWheels(); return R_TIMEOUT; }

  // stuck: wheels are told to move but have not moved for 1.5 s
  bool told = fabs(targetL) + fabs(targetR) > 20;
  bool moving = fabs(measL) + fabs(measR) > 15;
  if (told && !moving && el > 600) { if (!stuckSince) stuckSince = millis(); else if (millis() - stuckSince > 1500) { stopWheels(); return R_STUCK; } }
  else stuckSince = 0;

  switch (mv.type) {
    case MV_FWD: {
      if (mv.dist > 0 && done >= mv.dist) { stopWheels(); return R_DONE; }
      float sp = mv.speed;
      if (sonarFront() < SONAR_SLOW_MM) sp = min(sp, SPEED_SLOW);
      if (mv.dist > 0 && mv.dist - done < 80) sp = min(sp, SPEED_SLOW);
      float corr = constrain(wrap180(mv.head - heading) * 4.0, -60, 60);   // keep the line straight
      targetL = sp - corr; targetR = sp + corr;
      return R_RUNNING;
    }
    case MV_BACK: {
      if (done >= mv.dist) { stopWheels(); return R_DONE; }
      targetL = -mv.speed; targetR = -mv.speed;
      return R_RUNNING;
    }
    case MV_TURN: {
      float e = wrap180(mv.head - heading);
      if (fabs(e) < 3) { stopWheels(); return R_DONE; }
      float sp = constrain(fabs(e) * 2.0, 35, SPEED_TURN);
      targetL = e > 0 ? -sp : sp; targetR = -targetL;
      return R_RUNNING;
    }
    case MV_SPIRAL: {
      mv.radius = 120 + done / 40.0;           // the circle slowly opens up (about 2.5 cm per turn)
      if (mv.radius > 700) { stopWheels(); return R_DONE; }
      float v = mv.speed;
      float w = v / mv.radius;                 // rad/s
      targetL = v - w * TRACK_MM / 2; targetR = v + w * TRACK_MM / 2;
      return R_RUNNING;
    }
    default: return R_DONE;
  }
}

// ======================================================================================
// 11. CLEANING PLAN
// ======================================================================================
Mode mode = MODE_IDLE;
String message = "ready";

Pattern pat = PAT_SPIRAL;

// lanes
float laneHead = 0;        // heading of the current lane
int laneSide = 1;          // +1: next U-turn to the left, -1: to the right
int laneStage = 0;         // 0 lane, 1 back off, 2 first turn, 3 side step, 4 second turn
int failedSteps = 0;
// bounce
unsigned long bounceUntil = 0;
int bounceStage = 0;
int stuckCount = 0;
unsigned long cleanStart = 0;

void cleaningEquipment(bool on) { blowerOn(on); brushesOn(on); }

void startCleaning() {
  if (battV < BATT_LOW_V) { message = "battery too low to start"; return; }
  mode = MODE_CLEAN; cleanStart = millis(); stuckCount = 0; failedSteps = 0;
  pat = PAT_SPIRAL; startMove(MV_SPIRAL, 0, 0, SPEED_SLOW + 20, 90000);
  cleaningEquipment(true);
  message = "cleaning: spiral";
  Serial.println("START cleaning");
}
void stopAll(const char* why, Mode m) {
  mv.type = MV_NONE; stopWheels(); cleaningEquipment(false);
  mode = m; message = why;
  Serial.printf("STOP: %s\n", why);
}
void startLanes() {
  pat = PAT_LANES; laneStage = 0;
  laneHead = round(heading / 90.0) * 90.0;            // line the lanes up with the walls we started along
  startMove(MV_TURN, 0, laneHead, 0, 4000);
  laneStage = 4;                                      // after this turn, start a lane
  message = "cleaning: lanes";
}
void startBounce(unsigned long ms) {
  pat = PAT_BOUNCE; bounceUntil = millis() + ms; bounceStage = 0;
  startMove(MV_FWD, 0, heading, SPEED_CRUISE, 15000);
  message = "cleaning: bounce";
}

// decides the next move when the current one ends
void cleanPlan(Reason r) {
  lastReason = r;
  if (r == R_STUCK) {
    stuckCount++;
    Serial.printf("stuck (%d)\n", stuckCount);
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
  if (millis() - cleanStart > CLEAN_TIME_MS) { stopAll("finished (time)", MODE_DONE); return; }
  if (battV < BATT_LOW_V) { stopAll("battery low - please charge", MODE_DONE); return; }
  Reason r = moveUpdate();
  if (r != R_RUNNING) cleanPlan(r);
}

// manual driving (remote / phone): each press drives for 0.4 s
unsigned long manualUntil = 0;
void manualDrive(float l, float r) {
  if (mode == MODE_CLEAN) stopAll("manual", MODE_MANUAL);
  mode = MODE_MANUAL; mv.type = MV_NONE;
  targetL = l; targetR = r; manualUntil = millis() + 400;
}
void manualUpdate() {
  if (millis() > manualUntil) stopWheels();
  if ((bumpL || bumpR) && targetL + targetR > 0) stopWheels();   // no driving into things
}

// ======================================================================================
// 12. SAVED CALIBRATION
// ======================================================================================
Preferences prefs;
void loadSettings() {
  prefs.begin("chitti", true);
  countsPerRev = prefs.getFloat("cpr", countsPerRev);
  servoTrimUs = prefs.getInt("trim", 0);
  floorJump = prefs.getInt("fjump", floorJump);
  LEFT_INVERT = prefs.getBool("invL", LEFT_INVERT);
  RIGHT_INVERT = prefs.getBool("invR", RIGHT_INVERT);
  GYRO_SIGN = prefs.getFloat("gsign", GYRO_SIGN);
  prefs.end();
  mmPerTick = PI * WHEEL_DIA_MM / countsPerRev;
}
void saveSettings() {
  prefs.begin("chitti", false);
  prefs.putFloat("cpr", countsPerRev); prefs.putInt("trim", servoTrimUs); prefs.putInt("fjump", floorJump);
  prefs.putBool("invL", LEFT_INVERT); prefs.putBool("invR", RIGHT_INVERT); prefs.putFloat("gsign", GYRO_SIGN);
  prefs.end();
  mmPerTick = PI * WHEEL_DIA_MM / countsPerRev;
  Serial.println("settings saved");
}

// ======================================================================================
// 13. PHONE PAGE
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
<canvas id='m' width='90' height='90'></canvas><p>green = cleaned, red = obstacle, blue = Chitti</p>
<script>
function c(x){fetch('/cmd?c='+x)}
function s(){fetch('/state').then(r=>r.json()).then(d=>{document.getElementById('s').innerHTML=
'Mode: <b>'+d.mode+'</b> ('+d.msg+')<br>Pattern: '+d.pat+'<br>Battery: <b>'+d.bat+' V</b><br>Position: x '+d.x+' y '+d.y+' mm, heading '+d.h+'&deg;<br>'+
'Cleaned: '+d.cov+' m&sup2;, driven '+d.dist+' m<br>Sonar (R..L): '+d.son+' mm<br>Bumpers L/R: '+d.bl+'/'+d.br+'<br>Floor: '+d.fl+' mV, last room mark: '+d.room+'<br>WiFi: '+d.rssi+' dBm<br>Blower '+d.blow+' %'});}
function m(){fetch('/map').then(r=>r.text()).then(t=>{var g=document.getElementById('m').getContext('2d');var p=t.split('|');var q=p[0];
for(var i=0;i<90;i++)for(var j=0;j<90;j++){var v=q[i*90+j];g.fillStyle=v=='1'?'#7c7':(v=='2'?'#d33':'#eee');g.fillRect(i,89-j,1,1);}
var xy=p[1].split(',');g.fillStyle='#24f';g.fillRect(+xy[0]-1,89-xy[1]-1,3,3);});}
setInterval(s,1000);setInterval(m,3000);s();m();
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
  j += ",\"fl\":" + String(floorRaw) + ",\"room\":" + String(roomCode) + ",\"rssi\":" + String(WiFi.RSSI());
  j += ",\"blow\":" + String(blowerPct) + "}";
  server.send(200, "application/json", j);
}
void handleMap() {
  String s; s.reserve(MAP_N * MAP_N + 16);
  for (int i = 0; i < MAP_N; i++) for (int j = 0; j < MAP_N; j++) s += (char)('0' + gridMap[i][j]);
  int ci = (int)floor(posX / MAP_CELL) + MAP_N / 2, cj = (int)floor(posY / MAP_CELL) + MAP_N / 2;
  s += "|" + String(ci) + "," + String(cj);
  server.send(200, "text/plain", s);
}
void command(const String& c);
void handleCmd() { if (server.hasArg("c")) command(server.arg("c")); server.send(200, "text/plain", "ok"); }

// ======================================================================================
// 14. COMMANDS (phone, remote and Serial all end up here)
// ======================================================================================
void command(const String& c) {
  if (c == "start") { if (mode != MODE_CLEAN) startCleaning(); }
  else if (c == "stop") stopAll("stopped by you", MODE_IDLE);
  else if (c == "f") manualDrive(SPEED_CRUISE, SPEED_CRUISE);
  else if (c == "b") manualDrive(-SPEED_BACK, -SPEED_BACK);
  else if (c == "l") manualDrive(-SPEED_TURN, SPEED_TURN);
  else if (c == "r") manualDrive(SPEED_TURN, -SPEED_TURN);
  else if (c == "up") { blowerPct = min(100, blowerPct + 10); if (mode == MODE_CLEAN) blowerOn(true); }
  else if (c == "dn") { blowerPct = max(0, blowerPct - 10); if (mode == MODE_CLEAN) blowerOn(true); }
  else if (c == "spiral") { if (mode == MODE_CLEAN) { pat = PAT_SPIRAL; startMove(MV_SPIRAL, 0, 0, SPEED_SLOW + 20, 90000); } }
  else if (c == "lanes") { if (mode == MODE_CLEAN) startLanes(); }
  else if (c == "bounce") { if (mode == MODE_CLEAN) startBounce(60000); }
}

void irUpdate() {
  if (!IrReceiver.decode()) return;
  uint8_t cmd = IrReceiver.decodedIRData.command;
  bool repeat = IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT;
  IrReceiver.resume();
  if (repeat && !(cmd == IR_UP || cmd == IR_DOWN || cmd == IR_LEFT || cmd == IR_RIGHT)) return;
  if (cmd == IR_POWER) command(mode == MODE_CLEAN ? "stop" : "start");
  else if (cmd == IR_OK) command("stop");
  else if (cmd == IR_UP) command("f");
  else if (cmd == IR_DOWN) command("b");
  else if (cmd == IR_LEFT) command("l");
  else if (cmd == IR_RIGHT) command("r");
  else if (cmd == IR_VOLUP) command("up");
  else if (cmd == IR_VOLDN) command("dn");
  else if (cmd == IR_1) command("spiral");
  else if (cmd == IR_2) command("lanes");
  else if (cmd == IR_3) command("bounce");
  else Serial.printf("IR code 0x%02X (not used)\n", cmd);
}

// Serial keys - mostly for testing and calibration
bool calDriving = false;
long calStartL = 0, calStartR = 0;
void serialUpdate() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim();
  if (s.length() == 0) return;
  char k = s[0];
  if (k == 's') command("start");
  else if (k == 'x') command("stop");
  else if (k == 'w') command("f");
  else if (k == 'z') command("b");
  else if (k == 'a') command("l");
  else if (k == 'd') command("r");
  else if (k == 'p') {
    noInterrupts(); long l = encL, r = encR; interrupts();
    Serial.printf("bat %.2f V | enc L %ld R %ld | x %.0f y %.0f head %.1f | bump %d %d | floor %d (base %.0f) | sonar %d %d %d %d %d | gyro %s | bumper board %s\n",
                  battV, l, r, posX, posY, heading, bumpL, bumpR, floorRaw, floorBase,
                  sonarMm[0], sonarMm[1], sonarMm[2], sonarMm[3], sonarMm[4], gyroOk ? "ok" : "MISSING", pcfAddr ? "ok" : "MISSING");
  }
  else if (k == 'k') {      // calibration: drive 1 m straight
    if (mode == MODE_CLEAN) stopAll("calibration", MODE_IDLE);
    mode = MODE_MANUAL; startMove(MV_FWD, 1000, heading, SPEED_SLOW, 20000); calDriving = true;
    Serial.println("Driving 1000 mm. Measure the real distance, then type K followed by it, e.g. K950");
  }
  else if (k == 'K') {
    float real = s.substring(1).toFloat();
    if (real > 100) { countsPerRev = countsPerRev * 1000.0 / real; saveSettings(); Serial.printf("counts per wheel turn now %.1f\n", countsPerRev); }
  }
  else if (k == 'g') { stopAll("gyro calibration", MODE_IDLE); gyroCalibrate(); }
  else if (k == 't') { servoTrimUs += (s.length() > 1 && s[1] == '-') ? -10 : 10; servoTo(0); saveSettings(); Serial.printf("servo trim %d us\n", servoTrimUs); }
  else if (k == 'v') { sweepOn = !sweepOn; if (!sweepOn) servoTo(0); Serial.printf("sweep %s\n", sweepOn ? "on" : "off (centre)"); }
  else if (k == 'f') { int v = s.substring(1).toInt(); if (v > 50) { floorJump = v; saveSettings(); } Serial.printf("strip threshold %d mV (floor now %d, base %.0f)\n", floorJump, floorRaw, floorBase); }
  else if (k == '1') { LEFT_INVERT = !LEFT_INVERT; saveSettings(); Serial.printf("left wheel direction flipped (%d)\n", LEFT_INVERT); }
  else if (k == '2') { RIGHT_INVERT = !RIGHT_INVERT; saveSettings(); Serial.printf("right wheel direction flipped (%d)\n", RIGHT_INVERT); }
  else if (k == '3') { GYRO_SIGN = -GYRO_SIGN; saveSettings(); Serial.printf("gyro direction flipped (%.0f)\n", GYRO_SIGN); }
  else if (k == 'b') { blowerPct = constrain(s.substring(1).toInt(), 0, 100); blowerOn(blowerPct > 0); Serial.printf("blower %d %%\n", blowerPct); }
  else if (k == 'r') { brushPct = constrain(s.substring(1).toInt(), 0, 100); brushesOn(brushPct > 0); Serial.printf("brushes %d %%\n", brushPct); }
  else if (k == 'h') {
    Serial.println("s start | x stop | w/z/a/d drive | p print sensors | k drive 1 m, K<mm> calibrate");
    Serial.println("g gyro bias | t / t- servo trim | v sweep on/off | f<mV> strip threshold | 1/2/3 flip left/right/gyro");
    Serial.println("b<0-100> blower test | r<0-100> brush test | h help");
  }
}

// ======================================================================================
// 15. SETUP AND LOOP
// ======================================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(200);
  Serial.println("\n=== Chitti v1 ===");
  loadSettings();

  // blower first, at 0 %, so the controller arms
  pwmSetup(PIN_ESC, CH_ESC, 50, 16); pulseUs(PIN_ESC, CH_ESC, 1000);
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
  Serial.printf("Gyro %s\n", gyroOk ? "found - keep Chitti still..." : "NOT FOUND (heading from wheels)");
  if (gyroOk) gyroCalibrate();
  bumperBegin();
  IrReceiver.begin(PIN_IR, DISABLE_LED_FEEDBACK);
  memset(gridMap, 0, sizeof(gridMap));
  for (int i = 0; i < 20; i++) { batteryUpdate(); delay(5); }
  Serial.printf("Battery %.2f V\n", battV);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_NAME, WIFI_PASS);
  Serial.print("WiFi");
  unsigned long w0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - w0 < 10000) { delay(250); Serial.print("."); }
  if (WiFi.status() == WL_CONNECTED) {
    server.on("/", handleRoot); server.on("/state", handleState); server.on("/map", handleMap); server.on("/cmd", handleCmd);
    server.begin(); webOn = true;
    Serial.print("\nPhone page: http://"); Serial.println(WiFi.localIP());
  } else Serial.println("\nWiFi not found - remote and Serial still work");
  Serial.println("Type h for the Serial keys. Remote POWER = start / stop.");
  randomSeed(micros());
}

unsigned long t20 = 0, t500 = 0, t5s = 0;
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
    else if (mode == MODE_MANUAL) {
      if (calDriving) { Reason r = moveUpdate(); if (r != R_RUNNING) { calDriving = false; mode = MODE_IDLE; Serial.printf("1 m drive ended (%s)\n", reasonName[r]); } }
      else manualUpdate();
    }
  }
  if (millis() - t500 >= 500) {
    t500 = millis();
    batteryUpdate();
    if (battV < BATT_CRIT_V && mode != MODE_ERROR) stopAll("battery very low - everything off", MODE_ERROR);
  }
  if (mode == MODE_CLEAN && millis() - t5s >= 5000) {
    t5s = millis();
    Serial.printf("%s | %s | bat %.2f V | x %.0f y %.0f h %.0f | cleaned %.2f m2 | front %d mm | WiFi %d dBm\n",
                  modeName[mode], patName[pat], battV, posX, posY, wrap180(heading), coveredCells * 0.01, sonarFront(), WiFi.RSSI());
  }
}
