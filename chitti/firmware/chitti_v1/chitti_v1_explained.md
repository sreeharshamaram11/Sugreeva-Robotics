# Chitti v1: how the code works

File: `chitti_v1.ino`, about 800 lines in one file, 15 numbered sections. This guide follows the same sections. For each function it explains what it does, why, and the lines that matter.

---

## What Chitti can do: now and later

**Version 1 (this code)**

| # | Ability | How |
|---|---|---|
| 1 | Start and stop cleaning | Remote POWER, the phone page, or Serial `s` / `x` |
| 2 | Spiral at the start | Opening circle, radius 12 cm growing to 70 cm, then lanes |
| 3 | Straight back-and-forth lanes | Gyro holds the heading. At each wall it makes a U-turn 19 cm over and comes back |
| 4 | Bounce mode when boxed in | 2 side steps blocked in a row → 30 s of bounce-and-turn, then back to lanes |
| 5 | See obstacles before touching | Sonar sweeps 5 angles (−45° to +45°): slows below 30 cm, turns below 13 cm |
| 6 | Turn toward the open side | Compares the sonar distances on the left with those on the right |
| 7 | Bumpers | Left or right pressed → stop, back off, turn away from that side |
| 8 | Stuck wheel | Told to move but not moving for 1.5 s → back off. Stuck 3 times → stop with an error |
| 9 | Know its position | x, y in mm from the wheel turn sensors; heading from the gyro |
| 10 | Coverage map | 9 m × 9 m grid of 10 cm cells: cleaned, obstacle, not yet visited. Shown on the phone |
| 11 | Read floor strips (room marks) | Counts strips crossed within 15 cm: 1 strip = mark 1, 2 strips = mark 2. Logs where it was read and the WiFi signal there |
| 12 | Record WiFi signal | Shown live, and logged at every room mark (the data for room recognition later) |
| 13 | Blower and brushes | On while cleaning. Blower ramps over 5 s; VOL+ / VOL− change the blower in 10 % steps |
| 14 | Battery watch | Below 10.8 V: stops cleaning. Below 10.0 V: everything off |
| 15 | Manual driving | Remote arrows, phone arrows, or Serial w/z/a/d |
| 16 | Calibration, saved inside the ESP32 | Wheel distance, wheel and gyro direction, servo centre, strip threshold |

**Later versions (not in v1)**

| # | Ability | Needs |
|---|---|---|
| 17 | Know which room it is in from WiFi | Record the WiFi signal in each room (v1 already logs it), then match |
| 18 | Room entry and exit marks | Paper strip codes at each doorway. v1 already reads and logs them |
| 19 | Door finding | Remember the position where each room mark was read |
| 20 | Return to the charging point | Doors + positions + a dock with a mark in front of it |
| 21 | Clean room by room, remember finished rooms | Saved map + room list |
| 22 | Schedule and phone notifications | Built on the phone page |

---

## Section 1: Settings
All the numbers you might change, in one place.
- **WiFi name and password:** filled in.
- **Pins:** exactly as in the wiring book.
- **`WHEEL_DIA_MM 44`, `TRACK_MM 210.6`:** from the CAD (tyre centres at x = ±105.3 mm).
- **`LANE_MM 190`:** how far over each new lane is. Less than the robot's width, so lanes overlap.
- **`countsPerRev 700`:** **assumed.** It's the number of pulses on C1 per wheel turn. Serial `k` and `K` measure the real value and save it.
- **`LEFT_INVERT / RIGHT_INVERT / GYRO_SIGN`:** direction fixes, so you don't rewire. The right motor is mirrored, so it starts inverted.
- **Speeds:** in mm/s. Cruise 170 is about half of full speed, which is gentle on the bumpers.
- **Sonar:** slow down at 300 mm, act as if bumped at 130 mm.
- **Battery:** 10.8 V means "stop cleaning", 10.0 V means "everything off". That's 3.6 V and 3.33 V per cell.
- **IR codes:** the Elegoo remote codes measured on the Mapper.

## Section 2: PWM outputs
The ESP32 board package changed its PWM functions between version 2.x and 3.x. These 3 small functions hide that difference, so the sketch compiles on both.
- `pwmSetup(pin, ch, freq, bits)`: on 3.x, `ledcAttach` picks a channel itself. On 2.x, `ledcSetup` plus `ledcAttachPin` use the channel number given.
- `pwmWrite(pin, ch, duty)`: same idea for writing.
- `pulseUs(pin, ch, us)`: the blower controller and the servo want a 50 Hz pulse, 1000–2000 µs long. At 16 bits, the duty is `us × 65535 / 20000`.
- **Channel plan on 2.x:**
  - ESC and servo are on channels 0 and 1, which share timer 0. Both run at 50 Hz, so that's fine.
  - The two wheels are on channels 2 and 3, sharing a timer at 20 kHz.
  - Brushes are on channel 4.
  - 20 kHz is above hearing, so the motors don't whine.

## Section 3: Wheels
- **`isrL` / `isrR`:** interrupt functions, run on every rising edge of C1. They add `dirL` (+1 or −1) to the count. With only one channel, the sensor can't tell direction, so the code uses the direction it last commanded. `IRAM_ATTR` keeps them in fast memory, as interrupts need.
- **`setWheelPwm`:** sets the 2 direction pins and the PWM for one wheel. `invert` flips the sign first. Both direction pins low means the motor coasts.
- **`stopWheels`:** sets the speed targets to 0 and clears the controller's memory.
- **`wheelControl(dt)`, run 50 times a second:**
  1. Reads both counts with interrupts paused, so they can't change mid-read.
  2. Works out the speed: new ticks × mm per tick ÷ time.
  3. Speed controller, per wheel: `PWM = FF × target + KP × error + KI × integral`.
     - **FF:** the expected PWM for that speed. Full PWM is about 320 mm/s.
     - **KP:** corrects the error now.
     - **KI:** corrects a lasting error, like a heavier side or a tight gearbox.
     - The integral is limited (±150) so it can't wind up when a wheel is blocked.
  4. Remembers the direction sign for the interrupts, then drives the pins.

## Section 4: Gyro (MPU6050)
- **`gyroBegin`:**
  - Checks something answers at address 0x68.
  - Wakes it (register 0x6B = 0).
  - Turns on a 44 Hz filter (0x1A = 3) and sets the ±500°/s range (0x1B = 8), where one degree per second reads as 65.5.
- **`gyroCalibrate`:** averages 300 readings with the robot still. That average is the "bias", the reading at rest. It runs at power-up, so **keep Chitti still for 2 seconds after switching on.**
- **`gyroUpdate(dt)`:** turning rate = (reading − bias) ÷ 65.5. Heading += rate × time. Rates under 0.3°/s count as 0, so the heading doesn't creep while standing still.
- **`wrap180`:** keeps angles between −180 and +180, so "turn to 170°" from −170° is a short 20° turn.

## Section 5: Position and coverage map
- **`odometryUpdate`, 50 times a second:**
  - Distance = average of the two wheels' movement.
  - x += distance × cos(heading), y += distance × sin(heading).
  - If the gyro is missing, the heading comes from the difference between the wheels instead.
- **`markCell(x, y, v)`:** converts mm to a 10 cm cell; the start point is the middle of the 90 × 90 grid. It marks the cell cleaned (1) or obstacle (2) and counts cleaned cells, so 100 cells = 1 m².
- **`markObstacleAhead`:** marks the cell in front of the robot after a bump or a sonar stop.

## Section 6: Bumpers
- `#define WireB Wire1`: the ESP32 has 2 I2C buses. The gyro uses one (D21/D22); the bumper board uses the second (D5/D4).
- **`bumperBegin`:** tries every address a PCF8574 board can have, since boards differ: 0x20–0x27 for one chip version, 0x38–0x3F for the other. Then it writes 0xFF, which turns all 8 pins into inputs held high.
- **`bumperRead`:** reads 1 byte. Bit 0 is P0 (left), bit 1 is P1 (right). Pressed connects the pin to ground, so **0 means pressed**.

## Section 7: Sonar on the turret
- 5 angles: −45, −22, 0, +22, +45 degrees. **+ is left.**
- **`isrEcho`:** interrupt on the echo pin. It notes the time when the pin goes high and the length when it goes low, so the code never waits for an echo.
- **`servoTo(deg)`:** 1500 µs is centre, plus trim, plus 10.5 µs per degree.
- **`sonarUpdate`, every 140 ms:**
  1. Reads the last echo: µs × 0.1715 = mm, since sound covers 0.343 mm/µs there and back. No echo counts as far (2000 mm).
  2. Moves to the next angle, bouncing back and forth.
  3. Pings.

  One full sweep takes about 0.7 s.
- **`sonarFront`:** the nearest of the 3 middle angles.
- **`sonarOpenSide`:** left distances minus right distances. A positive number means more room on the left.

## Section 8: Floor sensor and room marks
- **`floorUpdate`, 50 times a second:**
  - Reads the floor sensor in mV.
  - `floorBase` slowly learns what the floor looks like, but only while not on a strip.
  - A reading more than `floorJump` (400 mV) away from the floor means a strip.
  - Arriving on a strip adds 1 to the count.
  - 15 cm after the first strip of a group, the group is done: `roomCode` = number of strips. The position and WiFi signal are printed.
- **Making marks:** stick 1, 2 or 3 strips of white paper, about 2 cm wide and 3 cm apart, across each doorway. Granite is dark, so white paper shows up clearly. Set the threshold with Serial `f` (see the calibration steps).

## Section 9: Battery, blower, brushes
- **`batteryUpdate`:** `analogReadMilliVolts` gives calibrated mV. × 6 for the 10k/2k divider, ÷ 1000 for volts. Smoothed so one bad reading can't stop the robot.
- **`blowerOn` / `blowerUpdate`:** set the wanted pulse, then move 4 µs every 20 ms toward it, so 0–100 % takes 5 s, like your suction tests. This protects the battery and the switch from a current surge.
- **`brushesOn`:** one PWM signal runs both brush motors, through the links under the brush driver.

## Section 10: Moves
The robot does one small move at a time.
- **Move types:**
  - **Forward:** holds a heading, up to a distance or until something stops it.
  - **Back:** a set distance.
  - **Turn:** to a heading.
  - **Spiral.**
- **`startMove(...)`:** stores the move and its start distance and time.
- **`moveUpdate()`, 50 times a second.** Returns "running" or the reason the move ended:
  1. **Forward-type moves:** a bumper → stop, mark obstacle. Sonar under 130 mm → same.
  2. **Timeout:** each move has a time limit, so nothing runs forever.
  3. **Stuck:** wheels told to move (over 20 mm/s) but measured under 15 mm/s for 1.5 s.
  4. **Forward:** heading error × 4 is added to one wheel and taken from the other, steering back onto the line (limited to ±60 mm/s). It slows near obstacles and near the end of a set distance.
  5. **Turn:** spins on the spot, slowing as it gets close; done within 3°.
  6. **Spiral:** radius = 12 cm + distance driven ÷ 40, so it opens about 2.5 cm per circle. Wheel speeds come from v ± ω × track ÷ 2.

## Section 11: The cleaning plan
- **`startCleaning`:** refuses if the battery is low. Otherwise starts the spiral and turns the blower and brushes on.
- **`stopAll(why, mode)`:** everything off, and the reason is shown on the phone.
- **`startLanes`:** rounds the current heading to the nearest 90°, so the lanes line up with the walls, turns to it, then starts a lane.
- **`cleanPlan(reason)`:** runs when a move ends and picks the next one.
  - **Stuck:** count it. On the 3rd time, stop with an error. Otherwise back off and bounce for 20 s.
  - **Spiral finished or hit:** switch to lanes.
  - **Lanes, step by step:**
    1. Lane ends → back off 4 cm.
    2. Quarter turn.
    3. Side step 19 cm.
    4. If the side step was blocked early twice in a row → bounce for 30 s.
    5. Quarter turn again, so it's now facing back the other way.
    6. Next lane.
    7. The U-turn side alternates left/right each lane, giving a zig-zag.
  - **Bounce:** forward until hit → back off 5 cm → turn 90–160°, away from the bumped side or toward the open side by sonar → forward again.
- **`cleanUpdate`:** checks the 25-minute limit and the battery, then runs the move.
- **Manual driving:** each press drives for 0.4 s. It never drives forward into a pressed bumper.

## Section 12: Saved calibration
`Preferences` stores values in the ESP32's flash memory, so they survive power-off and re-uploading. Saved values: counts per wheel turn, servo trim, strip threshold, the two wheel directions and the gyro direction.

## Section 13: Phone page
- `/`: the page. It refreshes the status every 1 s and the map every 3 s.
- `/state`: all the numbers as JSON.
- `/map`: 8100 digits (0/1/2) plus the robot's cell. The page draws them on a 90 × 90 canvas.
- `/cmd?c=...`: buttons: start, stop, arrows, blower + / −.

## Section 14: Commands
- `command()`: one place where the phone, the remote and Serial all end up, so they always behave the same.
- **IR remote:**

| Button | Does |
|---|---|
| POWER | start / stop |
| OK | stop |
| Arrows | drive |
| VOL+ / VOL− | blower |
| 1 / 2 / 3 | spiral / lanes / bounce |

  Held-down repeats only count for the arrows.
- **Serial keys:** type `h` for the list. Mostly for the calibration steps.

## Section 15: setup() and loop()
- **`setup()`, in order:**
  1. Settings.
  2. Blower at 0 %, so it arms.
  3. Servo centred.
  4. Motor pins.
  5. Interrupts.
  6. Gyro, then 2 s still while it calibrates.
  7. Bumper board.
  8. IR.
  9. Battery.
  10. WiFi, waiting up to 10 s; the robot works without it.
- **`loop()`:** never waits.
  - **Every pass:** phone, remote, Serial, sonar.
  - **Every 20 ms:** gyro, bumpers, floor sensor, wheel speed control, position, blower ramp, then the cleaning plan or manual driving.
  - **Every 0.5 s:** battery and the very-low check.
  - **Every 5 s while cleaning:** a status line on Serial.

---

## First-time steps (in this order)
1. **Install** IRremote 4.4 or newer. Board: DOIT ESP32 DEVKIT V1. Upload. Open Serial at 115200.
2. **Wheels off the floor:** robot on a box. Type `p`. It should print "Gyro ok" and "bumper board ok", a battery reading of about 11–12.6 V, and sonar numbers that change when you move your hand.
3. **Bumpers:** press each one and type `p`. bump 1 0 = left, 0 1 = right.
4. **Wheels:** `w` should turn both wheels forward. If one turns backwards, type `1` (left) or `2` (right), then `w` again. Then `a` and `d` to turn.
5. **Gyro direction:** type `p`, turn the robot left by hand about 90°, and type `p` again. The heading should go **up** by about 90. If it goes down, type `3`.
6. **Servo centre:** type `v` (sweep stops at centre). If the sonar isn't pointing straight ahead, type `t` or `t-` until it is. Then `v` again.
7. **Floor strip:** put a white strip under the floor sensor and type `f` on it and off it. Set the threshold halfway between the two readings with `f<number>`, e.g. `f300`.
8. **Distance:** on the floor, type `k`. It drives 1 m. Measure the real distance and type `K` and the number, e.g. `K930`.
9. **Clean:** remote POWER, or `s`. Watch the phone page; the address is printed on Serial.

The blower part of the code is ready, but run it only after the suction module is in. Test it with `b30` (30 %), and `b0` to stop.
