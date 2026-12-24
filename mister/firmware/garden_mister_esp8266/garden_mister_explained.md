# Garden Mister v2: how the code works

File: `garden_mister_esp8266.ino` (ESP8266 NodeMCU). This doc explains every part of the program: what each function does and why it is written that way.

## 1. What the mister does
A 12 V pump (EARTH 5002) pushes water from a tank through 20 fogger nozzles. The NodeMCU switches the pump with a relay. You can turn it on and off from:
- **the phone:** a web page with ON / OFF buttons;
- **a push button:** optional, on D2;
- **the Serial Monitor:** type `on` / `off`.

However it was started, the pump always switches itself off after `MAX_RUN_MS` (3 minutes).

**New in v2: the pump can never run dry.** An ultrasonic sensor (HC-SR04) on the tank lid measures how far down the water is.
- **Too little water:** the pump stops and stays locked until the tank is refilled.
- **Sensor stops answering:** the pump also stops. A broken sensor must never let the pump run dry.

## 2. Pins

| NodeMCU pin | Goes to | Why this pin |
|---|---|---|
| D1 | relay S (signal) | as in v1 |
| D2 | optional push button, other leg to GND | as in v1 (not fitted in the v7 box) |
| D5 | sensor TRIG | free and safe at start-up |
| D6 | sensor ECHO, **through the 1 kΩ / 2 kΩ divider** | free and safe at start-up |
| VIN / GND | +5 V / GND from the hub board | power |

**Pins to avoid:** D3, D4 and D8 decide how the ESP8266 starts up, so wiring a sensor to them can stop it booting. D5 and D6 have no such job.

**Why the divider:** the sensor's ECHO pin outputs 5 V, but ESP8266 pins are made for 3.3 V. The 1 kΩ and 2 kΩ resistors split the 5 V so D6 sees 5 × 2 / 3 = 3.3 V.

Wiring pictures (in `../../wiring/`):
- `mister_wiring_full.png`: the whole system.
- `mister_wiring_level_sensor.png`: only the new sensor, step by step.
- `mister_tank_sensor_setup.png`: where the sensor goes on the tank, and what each setting means.

## 3. First-time setup
1. Wire the sensor using `mister_wiring_level_sensor.png`. Do the checks in that picture **before** soldering.
2. Copy `secrets_example.h` to `secrets.h` in the sketch folder and put your WiFi name and password in it.
3. Upload. Open the Serial Monitor at 115200 baud, line ending "Newline".
4. Type `level`. Hold your hand 20 cm under the sensor: it should say about 20 cm.
5. Mount the sensor on the tank lid, pointing straight down. Then set up the tank:
   - **Tank empty:** type `empty`. The mister measures the distance to the bottom and saves it. You can also measure it with a tape and type it, for example `tank 42`.
   - **Tank full** (only for the % on the phone): type `full`.
   - **Minimum water:** `min 5` means the pump stops when less than 5 cm of water is left. Choose a value that keeps the pump's hose end under water.
6. Type `level` to check everything. The settings are saved and stay after power-off.

For bench tests, change `MAX_RUN_MS` to `10000` (10 s).

## 4. Commands (Serial Monitor)

| Command | Does |
|---|---|
| `on` / `off` | pump on / off (on is refused if the water is low or the sensor isn't working) |
| `level` | distance to the water, water depth, %, state, and all tank settings |
| `tank <cm>` | distance from the sensor face to the tank bottom |
| `empty` | with the tank empty: measures that distance now and saves it |
| `full` | with the tank full: measures the distance to the water now and saves it (only used for the %) |
| `min <cm>` | the pump stops when the water is shallower than this |
| `sensor on` / `sensor off` | water protection on / off. Off is only for testing without a sensor: **the pump can then run dry** |
| `help` | lists the commands |

## 5. The code, section by section

### Settings at the top
- **`MAX_RUN_MS`:** the longest a single run can last.
- **`PING_EVERY_MS` = 100:** one ultrasonic ping every 0.1 s.
- **`ECHO_TIMEOUT_US` = 15000:** if no echo comes back within 15 ms (2.5 m), the ping counts as bad. This also caps how long one ping can hold up the program.
- **`N_PINGS` = 5 and `MIN_GOOD_PINGS` = 3:** the level is the middle value (median) of the last 5 pings, and at least 3 of the 5 must be good.
- **`LOW_CONFIRM_MS` = 2000:** the water must read low for 2 s without a break before the pump is stopped. Ripples and splashes while pumping can't stop it by mistake.
- **`OK_CONFIRM_MS` = 3000** and **`RESTART_MARGIN_CM` = 3:** after a stop, the water must be 3 cm **above** the minimum for 3 s before the pump is unlocked. That gap is called hysteresis. Without it, a level sitting right at the minimum would switch the pump on and off again and again.
- **`FAULT_CONFIRM_MS` = 3000:** no good level for 3 s means the sensor has failed.

### `struct Settings` and `settingsSave()` / `settingsLoad()`
- The tank numbers live in the ESP8266's flash memory (the `EEPROM` library), so they survive power-off and uploading new code.
- **`magic`** is a fixed number that marks the record as ours.
- **`sum`** is a checksum (FNV-1a) of all the bytes. If the flash is empty, half-written or damaged, the magic or checksum won't match. `settingsLoad()` also checks every number is in a sensible range. If anything is wrong it uses safe defaults (tank 40 cm, full 8 cm, minimum 5 cm) and saves those.
- `settingsSave()` reports whether the flash write worked.

### `enum LevelState`
There are four states:
- **`LV_STARTING`:** still checking. The pump is locked.
- **`LV_OK`:** enough water. The pump may run.
- **`LV_LOW`:** too little water. The pump is locked until refilled.
- **`LV_FAULT`:** the sensor isn't answering. The pump is locked.

The enum sits near the top of the file because the Arduino IDE quietly adds a declaration for every function at the top of the sketch. A type has to exist before any of those declarations uses it.

### `pingOnce()`
1. A 10 µs pulse on TRIG makes the sensor send a burst of sound.
2. `pulseIn()` measures how long ECHO stays HIGH, which is the time the sound took to reach the water and come back. It gives up after 15 ms, so it can never freeze the program.
3. Sound covers one centimetre there and back in about 58 µs, so distance = time / 58.
4. Readings under 3 cm (too close for the sensor) or over 250 cm count as bad (−1).

### `levelUpdate()`: the heart of the protection (runs every loop, works every 0.1 s)
1. **One new ping** goes into a ring of the last 5 (`pingCm[]`). The oldest one is overwritten.
2. **Median:** the good pings are sorted (a small insertion sort) and the middle one is used. A single wild echo, such as a splash or an echo off the tank wall, can't move the median. With fewer than 3 good pings, the level is not updated at all.
3. **Water depth** = `tankCm` − distance. A reading past the bottom counts as 0.
4. **Fault check:** no good level for 3 s means `LV_FAULT`. When good readings come back, it goes to `LV_STARTING` and decides again.
5. **Timing a condition:** `condWas` records which condition is true right now (below the minimum / above the minimum / above the restart level), and `condSince` records when it became true. Any break restarts the clock, so a condition has to hold **without a break** for its whole time.
6. **State changes:**
   - STARTING → OK or LOW after 1 s.
   - OK → LOW after 2 s below the minimum.
   - LOW → OK after 3 s above minimum + 3 cm.

### `pumpAllowed()`, `lockReason()`, `checkPumpSafety()`
- `pumpAllowed()` is true only in `LV_OK`, or when protection is switched off.
- `checkPumpSafety()` runs every loop. If the pump is on but no longer allowed, it switches it off and records why: "low water", "water sensor fault" or "water level re-check".
- `lockReason()` turns the state into plain words for the Serial Monitor and the phone.

### `setPump()`
- This is still the **only** place the relay is switched, so phone, button, Serial, timer and water check all behave the same way.
- New in v2: a request to turn **on** is refused while `pumpAllowed()` is false, and it says why.
- `lastPumpNote` remembers why the pump last stopped or refused, so the phone page can show it.

### `levelRestart()`, `recomputeWater()`
- `levelRestart()` clears the ring of pings and restarts the fault timer. It runs at power-on (after the WiFi wait) and when you type `sensor on`.
- `recomputeWater()` works out the water depth again straight away when you change `tank`, so `level` shows the new depth at once instead of after the next ping.

### `ledUpdate()`
The blue NodeMCU LED shows the state without a phone:
- **solid:** pump running;
- **slow blink:** tank low;
- **fast blink:** sensor fault;
- **off:** ready.

This LED lights when the pin is LOW (active-LOW), hence `lit ? LOW : HIGH`.

### `handleRoot()`: the phone page
- The page refreshes itself every 3 s, so the water level stays live.
- It shows the water depth, the % of a full tank (with a bar), and a red box when the tank is low or the sensor has failed.
- The ON button is greyed out while the pump is locked.
- ON/OFF still answer with a 303 redirect back to the main page, so reloading the page can't switch the pump twice.

### `checkSerial()`
- Splits the typed line into its first word and an optional number (`first`, `num`).
- Every setting is checked before it's saved:
  - `tank` must be 10–250 cm and larger than full + min;
  - `empty` refuses a reading that's too close (the tank can't really be empty then);
  - `full` refuses a reading near the bottom;
  - `min` must leave room below the full level.
- A wrong value prints a message and changes nothing.

### `setup()` and `loop()`
- `setup()` sets the relay LOW (pump off) **before anything else**, so the pump can't twitch at power-on. Then it loads the settings, connects WiFi (up to 15 s, then carries on without it), starts the web page and finally `levelRestart()`.
- `loop()` never waits: `levelUpdate` → `checkPumpSafety` → button → Serial → auto-off timer → LED → WiFi check → web page. The longest pause is one ping (at most 15 ms every 0.1 s).

## 6. How it was tested
The program was compiled on a PC against stand-in ESP8266 libraries (with all warnings on, none left). It was then run against a simulated tank with noisy readings:

| Test | Result |
|---|---|
| Tank draining while pumping | pump stopped 2.07 s after the water crossed the minimum |
| Pressing ON with the tank low | refused, "tank low - refill it" |
| Refilled to just above the minimum (6.5 cm; unlock is 8 cm) | stayed locked (hysteresis working) |
| Refilled to 12 cm | unlocked after 3 s |
| Sensor unplugged while pumping | pump stopped within 3-4 s ("sensor fault"); ON refused until it answered again |
| 60 s at 6 cm (just above the 5 cm minimum) with 30 % missing pings and 20 % wild echoes | no false stop |
| Settings after a restart | kept |
| `sensor off` | pump runs with no protection (as intended, for bench tests only) |

## 7. If something is wrong

| You see | Check |
|---|---|
| `SENSOR FAULT` | the 4 sensor wires; 5 V on VCC (not 3.3 V); ECHO through the divider to D6; TRIG on D5 |
| Water level jumps around | sensor not straight down, or too close to a wall. Stand a wide plastic pipe in the water under it |
| Level wrong by a fixed amount | `tank` setting: type `empty` with the tank empty, or measure sensor face to bottom with a tape |
| Pump won't start, LED blinking slowly | tank below minimum + 3 cm: refill |
| Reads less than 3 cm / bad readings when full | the water is too close: keep at least 5 cm between the sensor and the full level |
