# Chitti v3.0: how the code works (final test code before mapping)

File: `chitti_v3.ino`, about 2000 lines. This doc covers everything that is new or changed since v2.1. Parts that are unchanged (wheel speed control, sonar sweep, cleaning patterns, IR remote, battery, blower start) work exactly as described in `chitti_v2_explained.md`, and each one has a short reminder here.

---

## 1. What changed from v2.1

| Area | v2.1 | v3.0 |
|---|---|---|
| Typed commands | Only the first letter counted, so "spot" would start cleaning (`s`) and "where" would drive (`w`) | Whole words are matched first. Single-letter keys only work when the line is **one letter, optionally followed by a number** (`r50`, `e-40`, `K985`, `t-`). Anything else prints `unknown command`. Capital letters typed on a phone are lowered (`R50` = `r50`), except the 4 keys that are meant to be capitals: `K`, `B`, `I`, `F` |
| Bumper | Only did something during cleaning or the `q` test | **Any new press** outside cleaning, tests and teaching backs off 5 cm at once (`bumperReflex`). Each press must read the same twice in a row (40 ms). `reflex` turns this on/off (saved) |
| Turret centre | `t` moved it 10 µs | `t` = +5 µs, `t-` = −5 µs, `trim <us>` sets an exact value. Each change prints the trim and roughly how many degrees it is |
| Floor strips | Counted by time (3 samples), threshold guessed | Counted by **distance driven**: a strip is 20–90 mm long. Calibrated with `fcal` (bare floor) and `ftape` (tape) |
| Rooms | Not there | 8 room slots, each with a name, a door strip code and 5 WiFi spots. Teach with `room` + `spot`; test with `where` and `check`; back up with `export` |
| Health | – | Watchdog, reason for the last restart, I2C health (gyro, bumpers), slowest-loop monitor, `health` command |
| Phone page | Arrow tap = 0.4 s of driving | **Hold** an arrow to keep driving. Shows the current room. Has a Rooms button row |

---

## 2. Where things are saved

All of these live in the ESP32's own flash memory, **not in the code**:
- they survive switching off;
- they survive uploading new code;
- only "Erase all flash" in the Arduino IDE Tools menu clears them. Leave it off, which is the default.

| Saved where | What |
|---|---|
| `"chitti"` settings | counts per wheel turn, servo trim, µs per degree, sweep width, wheel and gyro flips, battery scale, floor calibration (floor and tape mV, strips on/off, strip lengths), bumper reflex on/off, learned remote |
| `"rooms"` | one record per room slot (`r0`…`r7`), each with a checksum |

`export` prints every room as text lines starting with `RM`. Copy them to your phone notes; pasting them back restores the rooms.

**Not saved:** the map and the position. They start fresh at every power-on. That's the mapping stage, next.

---

## 3. Commands (Serial Monitor and the phone Terminal box)

| Command | Does |
|---|---|
| `rooms` | list all 8 slots: name, strips, which spots are recorded (`E1234`, `-` = missing), the room being taught, and where Chitti thinks it is |
| `room 1 kids 1` | slot 1 = "kids", door has 1 strip. Also makes slot 1 the room being taught. Hall halves: `room 5 hall-a 0` (0 = no strips) |
| `room 3` | teach slot 3 again (it must already have a name) |
| `spot` | record the next missing spot of the room being taught: first the entry (spot 0), then corners 1–4 |
| `spot 2` | re-record spot 2 only |
| `where` | one WiFi scan now, then a ranked list of rooms with a "difference" number in dB: smaller = more alike |
| `check` | tests the saved data: each spot is matched against all the other spots, as if Chitti were standing there. Prints OK / OK but close / CONFUSED |
| `export` | text backup of all rooms |
| `RM …` lines | restore from the backup (paste one line at a time) |
| `clear 3 yes` | wipe slot 3. The word `yes` is required, so a typo can't wipe a room |
| `scan` | list every WiFi network heard: dBm, ID, channel, name |
| `fcal` | floor calibration: drives 60 cm on bare granite |
| `ftape` | tape calibration: Chitti still, floor sensor over the tape, 1 s |
| `f` | show the floor calibration |
| `F` | floor reading 5 times a second for 10 s (`TAPE` / `floor`) |
| `strips` | door strips on/off (only after calibration) |
| `sv` | print every tape patch with its length, including the ignored ones |
| `slen 20 90` | change what counts as a strip (mm) |
| `reflex` | bumper back-off outside cleaning on/off |
| `t` / `t-` / `trim <us>` | turret centre trim |
| `health` | restart reason, slowest loop, missed I2C reads, WiFi scans ok/failed, door codes read |

The old keys are unchanged: `s x w z a d p l m n y c k K q e v sw u g 1 2 3 b r o B i I h`, `pin`, `wl`, `wr`, `reset`.

---

## 4. Section by section

### 0. Types (top of the file)
The Arduino IDE quietly writes a declaration for every function near the top of the file. Any type a function uses (enum or struct) must exist before that point, so all the types are at the very top:
- `Mode` gains `MODE_TEACH` (recording a WiFi spot).
- `TestKind` gains `T_FCAL` and `T_FTAPE`.
- `Fp` holds one WiFi scan: up to 24 networks, each with its 6-byte ID (the BSSID, unique to every router) and its strength in dBm.
- `Spot` is one saved place: up to 16 networks.
- `Room` is one slot as stored in flash: `magic` (a version stamp), `name`, `strips`, `used`, 5 `Spot`s and a `sum` (checksum).
- `Acc` adds up one network over the 3 teaching scans.

The `TeeOut` buffer grew from 6000 to 10000 characters so an `export` fits on the phone terminal. `mode`, `message`, `pat` and `test` moved up here because the room code needs them before the cleaning section.

### 1. Settings
These were added (all named, so they're easy to tune):
- `reflexOn`, `REFLEX_MM` (50 mm back-off).
- `ROOM_SCAN_EVERY_MS` (WiFi room check every 20 s while cleaning).
- `ROOM_SURE_DB` (4 dB): the best room must beat the next one by this much to be called "sure".
- `ROOM_CHANGE_DB` (3 dB): the WiFi alone may only change the room with this margin, twice in a row.
- `ROOM_NONE_DB` (12 dB): a scan worse than this matches no taught room.
- `DOOR_BIAS_DB` (4 dB): how much to trust "it was outside, so it is going in" after a door strip.

### 2. PWM
Unchanged. The channels are fixed in pairs: blower + servo 50 Hz, wheels 20 kHz, brushes 20 kHz.

### 3. Wheels
Unchanged: the speed controller and the encoder noise filter (counts only while driven, 250 µs minimum gap).

### 4. Gyro
- `gyroRawZ(int16_t& v)` now returns **true/false**. Before, a failed read returned 0, which looked like "turning at full speed the other way" and bent the heading.
- `gyroUpdate`: a missed read keeps the last heading. 50 misses in a row (1 s) means the gyro is lost; it prints `GYRO LOST` and the heading comes from the wheels from then on.
- `gyroCalibrate` refuses to calibrate if fewer than 200 of its 300 reads succeed.
- `g` tries to wake a lost gyro again.

### 5. Position and maps
Unchanged. Map value 3 now means "door strips read here" (D on the text map).

### 6. Bumpers
- `bumperFind()` looks for the bumper board on all 16 possible addresses and sets its pins as inputs.
- `bumperRead()`, every 20 ms:
  - copies the last values into `prevBumpL/R`;
  - reads the board;
  - a change only counts when two reads in a row agree (`rawLastL/R`). That is the 40 ms debounce: a single glitch can neither stop cleaning nor start a back-off.
  - 25 failed reads in a row (0.5 s) sets `bumperLost`: it prints the 4 wires to check, and if Chitti is cleaning it stops with an error, because cleaning without bumpers isn't safe.
  - while lost (or never found), it looks for the board again every 2 s and prints `Bumper board back` when it answers.
- `newBump()` is true only on the tick a bumper goes from released to pressed. That's what makes the back-off happen **once per press**, not over and over while you hold it.

### 7. Sonar and turret
Unchanged, except the trim commands (section 19). `servoTo()` still never goes past ±40°.

**Why it went further right than left:** the servo's real centre was a little to the right. The trim adds the same number of µs at every angle, so moving the centre left makes the sweep equal on both sides.

### 8. Floor sensor and door strips
- `floorUpdate()`, every 20 ms:
  1. `floorRaw` = average of 4 quick reads, to cut electrical noise.
  2. Off until calibrated (`stripsOn` and `floorCalibrated()`).
  3. Is it on tape now? It compares with `floorThr`, the halfway point between the floor and tape readings. There's a dead band (`floorHyst`, 15 % of the gap): it must pass the threshold by half the band to go *onto* tape and by half the band the other way to come off. That stops a reading sitting right at the threshold from flickering on/off.
  4. **Going onto tape:** remember `totalDist`, the distance driven so far, from the wheel encoders.
  5. **Coming off tape:** length = distance driven while on it.
     - 20–90 mm → a strip: `stripCount++`, and it prints `STRIP n (length)`.
     - shorter → a speck. The white specks in the granite are a few mm, so they're ignored.
     - longer, after strips were counted → something that isn't a strip, such as driving along a strip. The group is thrown away.
  6. **Group finished:** once it has driven 150 mm past the last strip, the door code = number of strips. It prints `DOOR CODE n`, stores it in `doorLog` (last 20), marks the map and calls `onDoorCode(n)`.
- **Why distance and not time:** at 9 cm/s a strip takes twice as long to cross as at 17 cm/s, so time rules break when speed changes. Distance doesn't care about speed. Turning on the spot adds almost no distance, so spinning over a strip can't count it twice.
- Pushing Chitti **by hand** counts nothing, because the encoders only count while the motors are driven (the noise filter). Test strips by driving.
- `floorCompute()` works out the threshold and the dead band from `floorMean` and `tapeMean`. It also learns whether tape reads higher or lower than the floor (`tapeAbove`), so it works however the sensor board is wired.
- `floorCalibrated()` needs both readings and at least 150 mV between them.

### 9. WiFi signal
Unchanged (the home router's signal, for the WiFi map).

### 10. Battery, blower, brushes
Unchanged.

### 11. Moves
Unchanged (forward, back, turn, spiral; stops for bump, sonar, timeout, stuck).

### 12. Rooms (all new)

**Storage**
- `roomSum()` makes a checksum (FNV-1a) of every byte of a room record. If even one byte in flash gets damaged, the sum won't match and `roomsLoad()` clears that slot with a message, rather than using bad data.
- `roomSave(i)` stamps `magic` and `sum`, then writes the record. If the flash write fails it prints `ERROR … NOT saved`.
- `roomsLoad()` at start-up reads all 8 slots. It skips slots with the wrong size (old format), wrong `magic` or wrong `sum`.

**Comparing two fingerprints**, `fpDist(...)`. The answer is in dB, and smaller means more alike:
- Every network in the saved spot: find it in the scan.
  - Missing counts as −95 dBm (just above the radio's noise floor).
  - Difference = |saved − now|, **capped at 20 dB**. One odd network, such as a phone hotspot switched off, can then only add a limited error.
- `apWeight()`: strong networks count up to 1.5×, weak ones down to 0.25×. Weak signals jump around more, so they're trusted less.
- Networks heard **now but not in the saved spot** count at half weight, and only if they're strong enough that the spot would have kept them. A spot keeps the strongest 16, so a weak 20th network missing from it means nothing.
- Result = weighted root-mean-square of the differences. With no networks in common the answer is 99 ("nothing alike").
- `roomVsScan(r, f)` uses the **closest** of the room's 5 spots: Chitti matches the room if it's near any of its spots.
- `rankRooms()` gives every taught room a distance and returns the best and second-best rooms.

Simulated check (in the PC test): the same place with ±3 dB noise gave 3.0; a different place gave 16.9; one weak network missing gave 1.8.

**Background WiFi scanner** (`scanUpdate`, every loop):
- A scan is *requested* with a reason (`requestScan`): teach, door, where, periodic or show. Requests made while a scan is running wait for the next scan. This matters for doors: the scan that decides a door must start **after** the door is crossed.
- `WiFi.scanNetworks(true, …)` runs the scan in the background (async), so the wheels, bumpers and sonar keep running. 120 ms per channel, about 1.7 s per scan.
- A failed start is retried after 1 s. A scan stuck for more than 8 s is cancelled and retried. Both are counted in `health`.
- When it finishes, the strongest 24 networks go into `lastScan`, and the result goes to whoever asked: `teachScanDone`, `roomScanDone`, or the printout for `scan`.

**Room tracking** (`onDoorCode`, `roomScanDone`, `setRoom`):
1. Strips crossed with code N → `roomWithCode(N)` finds the room with N strips.
2. Expected direction:
   - Chitti already thought it was in that room → it's probably **coming out** (`doorPrior = −1`);
   - otherwise → probably **going in** (+1).
3. A WiFi scan starts. By the time it finishes, Chitti is 20–40 cm past the door, on the new side.
4. Decision:
   - score "in that room" = its distance (minus 4 dB if "going in" was expected);
   - score "outside" = the best other room's distance (minus 4 dB if "coming out" was expected);
   - the lower score wins.
   So the strips say *which door*, and the WiFi only has to say *which side*. When the WiFi is unclear, the expected direction wins. If Chitti didn't know where it was before, the bias is only 1.5 dB.
5. If that room has no WiFi spots yet, the strips alone decide (in/out toggle).
6. **Rooms without strips** (the hall halves): every 20 s while cleaning, a `periodic` scan runs. The room only changes if a different room wins by ≥ 3 dB **in two scans in a row** (`candRoom`, `candCount`). One noisy scan can't flip it.
7. `setRoom()` prints `ROOM: now in master (door code 2 + WiFi)` only when the room actually changes.

**Your kids' room and master bedroom doors are 1.5–2 m apart, so their WiFi looks alike.** That's exactly why the strips matter there: 1 vs 2 strips tells them apart even when the WiFi can't.

**Teaching a spot** (`startTeach` → `teachScanDone` → `teachUpdate`):
1. `spot` stops everything (wheels, blower, brushes) and sets `MODE_TEACH`.
2. Scan 1 → turn 120° → scan 2 → turn 120° → scan 3 → turn back to the starting heading. The ESP32's antenna is stronger in some directions, so averaging 3 headings makes the spot fair however Chitti happens to face later.
3. Each network's readings are added up in `acc[]`.
4. It keeps networks heard in at least 2 of the 3 scans (1 of 3 if fewer than 3 networks pass). It then picks the 16 strongest by average and saves them.
5. It prints the number of networks and the strongest signal, and tells you the next spot to record.
- **Safety:** a bump or stall during a turn just scans anyway; more than 60 s total aborts without saving; driving it (any arrow) cancels teaching.

**Reports**
- `printRooms()`: the slot table plus the current room.
- `checkRooms()`: **leave-one-out test**. Each spot is treated as if it were a live scan:
  - its distance to the *other* spots of its own room;
  - its distance to the nearest spot of any *other* room.
  - Own room nearer = OK; nearer by less than 4 dB = "OK but close"; other room nearer = CONFUSED.
  This tells you **before** cleaning which rooms the WiFi can't separate. For those, the strips decide, or re-record the spots.
- `exportRooms()` / `importLine()`: the text backup. `cleanName()` keeps names to letters, digits, `-` and `_` (max 15 characters), so a name can't break the phone page. `stripCodeFree()` stops two rooms from having the same strip count.

### 13. Cleaning plan
Same patterns as before (spiral → lanes → bounce when boxed in). Added:
- `startCleaning()` refuses without a working bumper board.
- it asks for a room scan at the start and every 20 s.
- the 5-second status line shows the room.

`manualUpdate()` also runs the back-off move. `bumperReflex()` starts it on a new press when Chitti is idle, in manual, done or in error, and backs off 5 cm. It doesn't run during cleaning (the cleaning plan already backs off and turns), during tests (`q` tests this itself) or during teaching.

### 14. Tests
- `fcal` (`T_FCAL`): drives 60 cm on bare floor, recording every floor reading: average, lowest, highest. The lowest and highest show the specks.
- `ftape` (`T_FTAPE`): 50 readings (1 s) with Chitti still over the tape.
- After both, `floorReport()` prints floor, tape, the difference and the threshold.
  - Less than 150 mV apart → FAIL, and strips stay off.
  - Otherwise strips turn ON and everything is saved.
  - If specks reach the threshold, it says so. That's fine, because the 20 mm length rule ignores them.
- `y` self-test now also reports "floor strips calibrated" and how many rooms are taught.

### 15. IR remote
Unchanged.

### 16. Saved settings
New keys: floor calibration, strip lengths, reflex.

**Sanity limits:** if a saved value is impossible (counts per turn outside 100–5000, battery scale outside 4–8, …) the default is used instead, so a damaged setting can't make the robot do something wild.

### 17. Phone page
- `hold()` in the page's script: pressing an arrow sends the command at once and then every 250 ms until you lift your finger. Each command drives for 400 ms, so **letting go stops Chitti within 0.4 s** even if the WiFi drops mid-drive.
- The status shows `Room: <name> sure / probably / NOT sure`, and `(TAPE)` while the sensor is on tape.
- New button rows: Rooms (`rooms`, `spot`, `where`, `check`) and `health`, `F floor`.

### 18. Health
- `watchdogStart()`: if `loop()` doesn't run for 8 s, the ESP32 restarts. The motors stop because every pin resets. The next start-up prints `Last restart: WATCHDOG`. `loop()` calls `esp_task_wdt_reset()` each pass to say "still alive".
- `resetText()` tells you why the ESP32 last restarted. **BROWNOUT** means the voltage dipped: a low battery, or the blower starting too hard. That's very useful to know.
- `Wire.setTimeOut(20)`: a stuck I2C bus (loose wire) gives up after 20 ms instead of freezing.
- `loopMaxUs`: the slowest pass through `loop()` in the last 5 s, shown in `health`. Normal is a few ms. Hundreds of ms means something is blocking.
- `printHealth()`: everything above on 3 lines.

### 19. Commands
- `handleLine()` splits the line into the first word (`w`) and the rest. It checks whole words first, then single keys (`isKey`: one letter + an optional number), then prints `unknown`.
- `room` uses `strtok` to split `room 1 kids 1` into slot, name and strips.

### 20. Setup and loop
- Setup prints the restart reason and loads settings and rooms. If the home WiFi isn't found, Chitti's own WiFi still runs, and room scans still work, because scans hear every network and don't need a connection. Auto-reconnect is off in that case, so the search can't hide the Chitti network from your phone. Setup lists the rooms and starts the watchdog.
- Loop adds `scanUpdate()` on every pass, and `bumperReflex()` and `teachUpdate()` every 20 ms.
- `dt` is capped at 0.1 s, so one slow moment can't make a big jump in heading or speed.
- When idle, any leftover wheel command is cleared.

---

## 5. First run, step by step (do these in order)

**A. Upload and check**
1. Upload. Type `health`: last restart = power switched on (or restart command), gyro ok, bumper board ok.
2. Press a bumper by hand → `BUMP left -> backing off 50 mm`, and the wheels turn backwards briefly. That is the new reflex.

**B. Turret centre**
3. `e0`: look straight down Chitti's nose. If the sonar points right of centre, type `t` repeatedly until it's straight (`t-` if it moves the wrong way). Then `v` to sweep and check it swings equally.

**C. Floor strips**
4. Tape: yellow insulation tape is about 18 mm wide. For each "strip", lay **2 pieces side by side (~36 mm)** across the doorway, at right angles to the way Chitti drives through. Leave **5 cm gaps** between strips. Kids' room = 1 strip, master bedroom = 2, then 3, 4 for the next rooms. The hall gets none.
5. Chitti on bare granite, 60 cm clear ahead: `fcal`.
6. Put Chitti so the floor sensor (front centre, underneath) sits over a strip: `ftape`. It should print PASS and `strips calibrated and ON`.
7. Type `sv` (shows every patch), then drive across the kids' door strips. Expect `STRIP 1 (3x mm)` and `DOOR CODE 1`. Do the same at the master door: `DOOR CODE 2`. Specks show as `patch 6 mm ignored`. Type `sv` again to turn it off.

**D. Teach the rooms** (about 2 minutes per room)
8. `room 1 kids 1`. Drive (hold the arrows) to just inside the kids' door: `spot`. Wait for `SAVED` (~12 s; it turns around on the spot).
9. Drive to each corner, about 30 cm from both walls, and type `spot` at each (4 times).
10. Repeat for each room: `room 2 master 2`, `room 3 <name> 3`, `room 4 <name> 4`, `room 5 hall-a 0`, `room 6 hall-b 0`.
11. `check`. Every spot should say OK. Expect "close" or CONFUSED only between the kids' room and master bedroom; their strips decide those.
12. `export`, then screenshot or copy the lines as your backup.

**E. Test the room finder**
13. Drive into a room across its strips: `ROOM: now in kids (door code 1 + WiFi)`. Drive out: `ROOM: now in hall-a (left kids …)`.
14. In each room, type `where`. The right room should be first, ideally "sure".

Then send me the `check` and `where` output. That's the go-ahead for mapping.

---

## 6. Things to know (honest limits)

- **WiFi changes over time:** neighbours move routers, and phone hotspots come and go. The 20 dB cap and the strongest-16 rule soften this, but if `where` gets worse after weeks, re-record the spots. Each one takes 12 s.
- **Two hall halves without strips** are told apart by WiFi only. If `check` shows them CONFUSED, either merge them into one room or put a 5-strip code on the floor at the split line.
- **If the floor sensor gets dusty**, the tape reading drops. Run `ftape` again if strips stop being read.
- **Strip lengths are checked with the encoders,** so run `k`/`K` first if you haven't yet.
