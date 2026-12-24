# Chitti v2 — how the code works

File: `chitti_v2/chitti_v2.ino` (the folder name and file name must match in the Arduino IDE).
Board: DOIT ESP32 DEVKIT V1. Library: IRremote 4.4 or newer. Serial Monitor: 115200 baud, line ending "Newline".

## What changed from v1

| Item | v1 | v2 |
|---|---|---|
| Servo sweep | ±45°, pinged while the servo was still moving | **±40° from the robot's centre line**, hard limit in `servoTo()`. Waits 110 ms for the servo to arrive, then pings, so each reading belongs to the right angle |
| Servo scale | fixed 10.5 µs per degree | `u<value>` sets µs per degree (default 11). A negative value flips a servo mounted backwards |
| Sonar map | obstacle marked only when it stopped | **every sonar reading under 80 cm is drawn on the map** as an obstacle square |
| Remote | Elegoo codes only, light filtering | **filter: one press = one action.** Ignores noise, broken signals, other remotes, repeat codes, and the same button again within 350 ms. `I` learns any remote's buttons, `i` shows what is accepted and what is ignored |
| WiFi | signal printed now and then | **smoothed signal every 0.5 s**, stored per 10 cm square as a **WiFi map** (phone button), logged with each room mark, `n` prints it |
| Wheel turn sensors | only seen in `p` | **`c` wheel-turn test** (each wheel exactly 1 turn, and checks the other counter stays still). **`k` now reports both counts** against what 1 m should give |
| Bumping | only inside cleaning | **`q` bump test**: drive until it touches, back 10 cm, turn 90° away from the side that was hit |
| Self test | none | **`y`**: about 20 automatic PASS / FAIL checks |
| Prints | `p` only | bumper press / release, strip seen, room mark, pattern changes and move endings print by themselves. `l` live print, `m` map in text, `F` floor live |

## What changed in v2.1 (4 Dec)

| Item | v2 | v2.1 |
|---|---|---|
| Testing from the phone | phone page had only buttons and maps | **Terminal on the phone page**: the same text as the Serial Monitor, plus a box (and quick buttons) to type the same keys. No laptop or EN button needed |
| WiFi | home WiFi only | **Own WiFi "Chitti"** (password chitti123, page at 192.168.4.1) **plus** the home WiFi when it is found, on the same channel. If the home WiFi isn't found, only "Chitti" runs and WiFi strength reads 0 |
| ESC start | 0 % pulses from power-up | **No pulses until the blower is first used**, then 3 s at 0 % so it arms. Fixes the "no beeps when the laptop was plugged in first" problem |
| Blower % | 1 % = 1010 µs, so nothing happened below ~17 % | **1 % = 1170 µs, 100 % = 2000 µs**: every percent now turns the motor. The default 60 % is now 1668 µs, a little stronger than before (1600 µs) |
| Restart | EN button | `reset` typed, or the "restart ESP32" button |
| Battery reading | one reading every 0.5 s, smoothed; a single dip under 10.0 V latched ERROR | **32 readings averaged** each time (`battReadNow`), then smoothed. Low-battery stops only after the reading **stays** low: 10 s for "battery low", 5 s for "everything off" (`battLowFor`). `B<multimeter volts>` matches Chitti's reading to your meter and saves the scale (`battScale`). The cut-offs act **only while cleaning**; during tests a low reading only prints a note once a minute, so a doubtful reading can't block the tests (the BMS still protects the cells). `p` also prints the raw battery-pin millivolts |

How the terminal works:
- `TeeOut Out` is a small class built on Arduino's `Print`. Every `Out.printf` / `Out.println` goes to the USB Serial **and** into a 6000-character ring buffer.
- `/log` sends that buffer to the phone, which refreshes it every second.
- `/line?s=...` takes a typed line and runs it through `handleLine()`, the same function the Serial Monitor uses. So every key works the same in both places, and typed lines are echoed with `> `.


## Changes 8 Dec evening
- **Wheel directions fixed in the code.** Both wheels ran backward on `w`, so the defaults are now `LEFT_INVERT = true`, `RIGHT_INVERT = false`. They're saved under new names (`invL2`, `invR2`), so old saved flips can't undo this. `1` / `2` still flip a wheel if ever needed.
- **Turret sweep width.** `sw<10-40>`, e.g. `sw25`, sets the sweep to −25…+25° around straight ahead (0° = the robot's forward direction, at right angles to the wheel axle; set the centre exactly with `t` / `t-`). `setSweep()` rebuilds the 5 angles as edge, half, centre, half, edge, and the width is saved (`swh`).
- **Floor strips OFF until calibrated.** `stripsOn = false`: the floor sensor is still read (`p`, `F`), but no STRIP / ROOM MARK lines or marks are made. Type `strips` to turn them on after calibration.
- **Strip noise filter.** A strip only counts after 3 readings in a row, 60 ms. One-sample spikes from motor noise are ignored.
- **Noise protection, all together:**

  | Reading | Protection |
  |---|---|
  | Wheel counts | counted only while that wheel is driven (plus 400 ms), and spikes under 250 µs apart ignored |
  | Battery | 32 readings averaged, then smoothed; cut-offs only after 5–10 s low |
  | Remote | noise, broken signals, other remotes and repeats ignored |
  | Floor strips | 3 readings in a row |
  | Sonar | timed by sound echoes, so motor noise doesn't affect it |
  | Bumpers, gyro | digital (I2C), not affected |

  The real cure is still hardware: 0.1 µF across each brush motor, and 10k pull-ups on D34/D35.

## Serial keys

| Key | Does |
|---|---|
| `s` / `x` | start cleaning / stop everything |
| `w` `z` `a` `d` | forward 1.5 s / back 1.5 s / turn left 1 s / turn right 1 s (slow) |
| `pin 25` (or 26, 27, 33, 14, 13, 12, 16) | **pin finder**: detaches the motor PWM, sets only that ESP32 pin HIGH (3.3 V) and all other motor pins LOW, and holds it. Probe the driver pads; the one reading 3.3 V is where that wire really lands. `pinFinder` keeps the wheel, brush and blower code from touching the pins until you type `reset` |
| `wl` / `wr` | only the left / right wheel, forward for 5 s: time to measure the driver output with the meter |
| `p` | print every sensor once |
| `l` | live print twice a second (on/off) |
| `m` | map around Chitti as text, plus the list of room marks |
| `n` | WiFi signal now and average |
| `F` | floor sensor 5 times a second for 10 s |
| `y` | self test (robot on the floor, 50 cm clear in front, a wall within 2 m) |
| `c` | wheel-turn test |
| `k`, then `K<mm>` | drive 1 m and compare counts, then type the real distance to correct the counts per turn |
| `q` | bump test |
| `e<deg>` | point the sonar at an angle between −40 and 40 (+ = left), print 5 distances |
| `v` | sweep on / off |
| `t` / `t-` | nudge the servo centre by 10 µs (saved) |
| `u<num>` | servo µs per degree (saved), e.g. `u11`, `u-11` if it turns the wrong way |
| `i` | remote test on / off |
| `I` | learn remote buttons |
| `f<mV>` | strip threshold (saved) |
| `g` | re-zero the gyro (keep still) |
| `1` `2` `3` | flip left wheel / right wheel / gyro direction (saved) |
| `b<0-100>` | blower percent (ramps over 5 s) |
| `r<0-100>` | side brushes percent |
| `o` | clear the map, position back to 0,0 |
| `B<volts>` | type what the multimeter shows on the battery, e.g. `B11.62`. Chitti's battery reading is scaled to match it (saved) |
| `reset` | restart the ESP32, same as pressing EN (the board is mounted upside down). Keep Chitti still for 2 s after. A whole word, so a phone keyboard that capitalises the first letter (r50 to R50) can't restart it by accident; the phone box also has auto-capitals turned off |
| `h` | help |

## Section by section

### Top: types
`enum`s (MoveType, Reason, Mode, Pattern, TestKind) sit right after the `#include`s. The Arduino IDE writes hidden function declarations near the top of the file. A function that uses a type declared further down would then fail to compile, so the types go first. Each name array (`reasonName`, `modeName`, `patName`) turns a number into words for printing. `MODE_TEST` is new: while a test runs, cleaning and manual code stay out of the way.

### 1. Settings
All the numbers you might tune live here: WiFi, pins, robot size, speeds, sonar distances, sweep angles, battery limits, and blower and brush percent.
- `SONAR_AHEAD_MM = 60`: how far the sonar sits in front of the axle centre. The map uses it to place obstacles. If obstacles on the map look shifted, measure this on the robot.
- `sweepDeg = {-40,-20,0,20,40}`: the five angles the turret visits.
- `servoUsPerDeg = 11`: an SG90 moves about 90° for 1000 µs of pulse change. 1000 / 90 ≈ 11.

### 2. PWM outputs
**Fixed channels (7 Dec).** The ESP32 makes PWM signals on channels that work in pairs sharing one timer (0+1, 2+3, 4+5 ...), and both channels of a pair must run at the same frequency. On board package 3.x the code used to let `ledcAttach` pick channels automatically, which paired the left wheel (20 kHz) with the servo (50 Hz). The result: the left wheel, the blower and the brushes did nothing. Now `ledcAttachChannel` uses fixed channels:
- channel 0 = blower and channel 1 = servo, both 50 Hz;
- channels 2 and 3 = left and right wheel, both 20 kHz;
- channel 4 = brushes, 20 kHz.

Each attach prints a `PWM pin .. on channel .. : ok / FAILED` line at start-up.

`pwmSetup` / `pwmWrite` hide the difference between ESP32 board package 2.x (`ledcSetup` + channel) and 3.x (`ledcAttach` by pin). `pulseUs` turns a pulse width in µs into a 16-bit duty at 50 Hz (20 000 µs period). The ESC and the servo both use it.

### 3. Wheels
- `isrL` / `isrR` run on every rising edge of each motor's C1 wire. With one channel the ESP32 can't tell which way the wheel turns. So it adds `dirL` / `dirR`, the sign of the last PWM it sent. That is why, in the `c` test, a counter moves only when its own wheel is driven.
- **Noise filter (8 Dec).** Brush-motor sparks once made about 180 000 false counts. Two guards in the interrupt now:
  1. a wheel only counts while it is driven, or up to 400 ms after while it coasts (`liveL/liveR`, set in `wheelControl`);
  2. edges closer than 250 µs are ignored, because at full speed real edges are about 600 µs apart.

  The cost: pushing Chitti by hand no longer moves its position.
- `readEnc` copies both counters with interrupts off, so a half-updated number is never read.
- `wheelControl` runs every 20 ms:
  1. measured speed = ticks since last time × mm per tick ÷ time;
  2. PWM = feed-forward (target × 1023/320) + P × error + I × summed error;
  3. the sum is capped at ±150 so it can't wind up when a wheel is blocked.
- `setWheelPwm` sets the two direction pins and the PWM. `invert` flips one side because the right motor is mirrored.

### 4. Gyro
Raw register reads from the MPU6050 (no library).
- `gyroBegin` wakes it, sets a 44 Hz filter and ±500 °/s range.
- `gyroCalibrate` averages 300 still readings as the bias. A bias above 400 prints a warning: Chitti moved during the 2 s, so type `g` with it still.
- `gyroUpdate` subtracts the bias, converts to °/s (÷65.5), ignores under 0.3 °/s (drift), and adds rate × time to `heading`.
- `GYRO_SIGN` makes "turn left = heading goes up" true whichever way up the chip is mounted.

### 5. Position and maps
- `odometryUpdate`: distance = average of both wheels' mm since last time. Position moves that far along `heading`, so the gyro gives direction and the wheels give distance. Each 20 ms the square under the robot is marked cleaned.
- `gridMap` holds 90 × 90 squares of 10 cm, with the start in the middle. Values: 0 unknown, 1 cleaned, 2 obstacle, 3 room mark.
- `markCell` rules:
  - cleaned overwrites obstacle, because the robot physically drove there;
  - obstacle only goes on unknown squares, so sonar noise can't paint over floor it already cleaned;
  - room mark overwrites anything.
- `rssiMap` holds WiFi dBm per square (0 = not measured).
- `cellOf` converts mm to a square index and says whether it is inside the map.
- `clearMap` (key `o`) resets everything.

### 6. Bumpers
`WireB` is `Wire1`, the second I2C bus on pins 5/4. `bumperBegin` tries every PCF8574 address and keeps the one that answers. `bumperRead` reads one byte: bit 0 is left, bit 1 is right, and 0 means pressed. New in v2: it prints `BUMPER left pressed` / `released` whenever a bumper changes.

### 7. Sonar on the turret
A small two-step machine in `sonarUpdate`:
- **Phase 0:** the servo was just told to move. Wait 110 ms (an SG90 needs about 35 ms for 20°, so this is safe), then ping.
- **Phase 1:** wait 35 ms. Sound to 2 m and back takes 12 ms, so the echo is in. Then:
  1. convert to mm (µs × 0.1715);
  2. store it for that angle;
  3. draw it on the map;
  4. step to the next angle and move the servo.
- `isrEcho` times the ECHO pulse with interrupts, so nothing waits.
- `servoTo` clamps to ±40° and sends 1500 + trim + angle × µs per degree.
- `sonarMapHit` places a reading on the map. Start at the sonar (60 mm in front of the axle), go `d` mm along heading + servo angle, and mark that square as an obstacle. Only readings from 6 cm to 80 cm count; farther ones are too fuzzy.
- With the sweep off (`e` or `v`), the servo holds one angle and `e` prints 5 readings.
- `sonarFront` = closest of −20°, 0° and +20°. `sonarOpenSide` compares left and right room.

### 8. Floor sensor and room marks
- `floorBase` slowly learns plain floor. A reading more than `floorJump` mV away from it is a strip.
- Each new strip prints `STRIP seen (n in this group)`.
- 15 cm after the first strip of a group, the group is closed: room code = number of strips. It is stored in `marks[]` with x, y and the WiFi strength, drawn purple on the map, and printed as `ROOM MARK`.

### 9. WiFi signal
- `rssiNow` gives 0 when not connected.
- `wifiSignalUpdate` runs every 0.5 s. It smooths the signal (80 % old + 20 % new, so one bad reading doesn't jump it) and blends it into the square the robot is on.
- This is the data the next version uses to tell rooms apart: each room has its own WiFi "fingerprint".

### 10. Battery, blower, brushes
- Battery = pin mV × 6 (10k + 2k divider), smoothed.
- The blower ramps 4 µs every 20 ms, so 0 to 100 % takes 5 s. This is gentle on the ESC, the battery and the impeller.
- The brushes are one PWM output for both BO motors.

### 11. Moves
One `Move` at a time: forward (holds a heading, slows near things and near the end), back, turn to a heading, or spiral. `moveUpdate` runs every 20 ms and returns `R_RUNNING` until the move ends, then says why:
- bump left / right / both;
- sonar closer than 13 cm (`ignoreSonar` turns this off only for the bump test);
- timeout;
- stuck (told to move but under 15 mm/s for 1.5 s);
- done.

New in v2: a finished move sets itself to `MV_NONE`, so nothing keeps driving by mistake.

### 12. Cleaning plan
- **Spiral** first, opening about 2.5 cm per turn, out to a 70 cm radius.
- Then **lanes**, lined up with the nearest 90° of the start heading. Each lane end runs: back off → quarter turn → side step 19 cm → quarter turn → next lane.
- Two side steps blocked in a row means it is boxed in, so it switches to **bounce** for 30 s: back off, turn 90–160° toward the open side (away from the bumper that was hit), go straight.
- Stuck 3 times = stop with error.
- Stops at 25 min or below 10.8 V.
- Pattern changes, U-turns and every move that didn't simply finish (for example `move ended: bump left`) are printed, so you can follow it on the Serial Monitor.

Manual driving: `manualDrive` runs for a set time and then stops by itself. `manualHold` keeps it going while a remote arrow is held. It never drives forward into a pressed bumper.

### 13. Tests
All tests run inside `testUpdate()` as a small step-by-step machine (`tStage`), every 20 ms, so the robot keeps measuring while it tests. `report()` prints `PASS` or `FAIL` and counts them. `testMark()` saves the counters, heading and time at the start of each step, so each check uses only what happened in that step.
- **`c` wheel-turn:** drives the left wheel at 50 mm/s until its counter reaches one turn (`countsPerRev`), then the right wheel. It checks:
  - each counter reached one turn;
  - **the other counter stayed still**, which catches swapped or shorted sensor wires;
  - by eye, that each tape mark on the tyre came back to the top.
- **`k` 1 m:** drives 1000 mm by the counters and prints both counts against what 1 m should give. It checks that both counts went up, that they are within 5 % of each other, and that the heading held within 4°. Then measure with a tape and type `K<real mm>`.
- **`q` bump:** sonar off, slow forward until a bumper touches. It checks the bumper stopped it, then backs 100 mm (both counters must go down), then turns 90° away from the side that was hit (left hit → turns right).
- **`y` self test:**
  1. gyro, bumper board, bumpers not stuck, battery 10.5–12.9 V, WiFi, sonar hears echoes, floor reading sensible;
  2. drives 1.5 s: both counters count, the two are within 15 %, and it drove straight;
  3. turns left 1.5 s: wheels go opposite ways, the gyro sees a left turn (tells you to type `3` if it turned the wrong way), and the gyro and wheel angles agree;
  4. spins the brushes for 2 s for you to look at.

### 14. IR remote filter
A remote press often shows up as 2–5 signals: the real code, repeat codes while held, and with many LED remotes the full code sent 2–3 times. Light and motor noise also make junk. `irUpdate` drops a signal if it is:
1. `UNKNOWN` protocol (noise);
2. parity failed (broken signal);
3. from a different protocol or address than the learned remote;
4. a repeat code, or the same button again within 350 ms.

Only what passes counts as one press. Holding an arrow still drives smoothly: rule 4 ignores the repeats as new presses, but `manualHold()` extends the drive.

`I` (learn) asks for 11 buttons in turn: POWER, OK, the four arrows, VOL+, VOL−, 1, 2, 3.
- Any buttons will do, and the same button can't be used twice.
- All must come from one remote.
- The learned remote is saved, and from then on all other remotes are ignored.

Without learning, the Elegoo codes are used and any remote is accepted. `i` (test) prints `IR press #n: <button>` for each accepted press and `(ignored: why)` for each dropped signal. **One press must give exactly one `IR press` line.**

### 15. Saved settings
`Preferences` keeps these after power-off: counts per turn, servo trim, servo µs per degree, strip threshold, wheel and gyro flips, and the learned remote. `prefs.isKey("irc")` makes sure the Elegoo defaults stay until a remote is learned.

### 16. Phone page
`/state` (JSON, every 1 s), `/map` and `/wmap` (one character per square, every 3 s), `/cmd?c=...` (buttons). The "show WiFi map" button switches the picture: red = weak signal, green = strong, grey = not measured. The cleaning map shows green = cleaned, red = obstacle, purple = room mark, blue = Chitti. If WiFi wasn't there at power-up, the page starts by itself once it connects.

### 17. Commands
Phone, remote and Serial all call `command()`, so each control behaves the same. `printMap` prints a 41 × 41 text map centred on Chitti, plus the list of room marks with their WiFi strength.

### 18. Setup and loop
- **Setup order:**
  1. blower at 0 % first, so the ESC arms;
  2. servo centre;
  3. wheel and brush PWM;
  4. sensors and interrupts;
  5. gyro bias (keep still);
  6. bumper board;
  7. remote;
  8. battery;
  9. WiFi (waits up to 10 s, then keeps trying in the background).
- **Loop:** web, remote, Serial and sonar run every pass.
  - Every 20 ms: gyro, bumpers, floor, wheel speed control, position, blower ramp, then cleaning, test or manual.
  - Every 200 ms: floor live print.
  - Every 500 ms: battery, WiFi signal, late web start, battery-critical stop, live print.
  - Every 5 s while cleaning: a status line.

## First time
1. Install IRremote. Open `chitti_v2.ino`, choose the board DOIT ESP32 DEVKIT V1, then Verify and Upload.
2. Serial Monitor 115200, Newline. Press EN, keep Chitti still for 2 s (gyro zero).
3. Wheels off the floor: `c`, then `w`, `z`, `a`, `d`.
4. Servo: `e0`, `e40`, `e-40`, then fix with `t` and `u`.
5. Remote: `I` to learn, `i` to test.
6. On the floor: `y`, `k`, `q`.
7. Then `s` to clean, and check the phone maps.
