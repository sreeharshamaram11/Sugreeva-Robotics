# chitti_suction_10pct_2min (v3, phone control) — how it works

A test sketch that only runs the blower: 10 % for 2 minutes, with everything else in Chitti held off. You control it from your phone, so no laptop or EN button is needed.

## How to use
1. Upload once from the laptop, then unplug the USB.
2. Rocker ON. The ESC plays its power-up tune. No arming beeps yet, because there's no signal.
3. Phone WiFi: join **Chitti**, password **chitti123**. Open **http://192.168.4.1**.
4. Press **START**. The ESC beeps (armed), then the blower ramps to 10 %.
5. Buttons: STOP, 10–50 %, restart ESP32. The black box under the buttons is the live log, the same text the Serial Monitor shows.

## Why the ESC didn't beep before
With the laptop plugged in, the ESP32 was already running and sending pulses on the orange wire *before* the ESC had battery power. A little current flows through the ESC's signal input and half-powers its chip. When the battery then switches on, the chip doesn't do a clean start, so you get no tune and no arming.

**Fix:** the signal wire is held LOW, with no pulses at all, until you press START. The ESC always gets battery power first, then the signal.

## Top
- `AP_NAME / AP_PASS`: Chitti's own WiFi network, so your phone can always reach it at 192.168.4.1, wherever you are.
- `PIN_ESC 16`, `OFF_PINS`: the ESC signal pin, plus the wheel, brush and sonar-trigger pins, which are held LOW so nothing else moves.
- `US_MIN / US_MAX`: 1000 µs = stop, 2000 µs = full. So 10 % = 1100 µs.
- `ARM_MS 3000`: after START, 3 s at 0 % so the ESC arms.
- `RUN_MS`, `RAMP_DOWN_MS`, `STEP_US`: 2 minutes in total. The throttle moves 1 µs every 20 ms, so it never jumps.
- `escOn`: false until the first START, which means the pin is a plain LOW output.

## The log
- `logf()` works like `printf`. Each line goes to the Serial Monitor **and** into a ring of the last 40 lines (`logLines`, `logHead`, `logCount`).
- The phone page fetches those lines every second.
- Each line starts with the seconds since boot.

## PWM helpers
- `pwmSetup`: starts a 50 Hz, 16-bit PWM on a pin. It works on ESP32 board package 2.x and 3.x.
- `writeUs`: converts µs to duty (µs × 65535 / 20000) and sends it.
- `battery()`: pin mV × 6 (10k + 2k divider).
- `pctToUs`: percent to pulse width.
- `runMs()`: time since the run started. It is **negative** during the 3 s arming wait, because `runStart` is set 3 s in the future.

## Actions
- `startRun()`:
  - On the first START it turns the PWM on at 0 % (`escOn = true`) and sets the run start 3 s ahead.
  - On later STARTs the ESC is already armed, so it starts at once.
- `stopNow()`: throttle straight to 0 %. The impeller coasts down and the signal keeps going at 0 %, so the ESC stays armed.
- `command()`: one place for every control. Serial keys and phone buttons both call it.
  - `s` start, `x` stop, `1`–`5` target 10–50 %.
  - `r` = `ESP.restart()`, the same as pressing EN.

## Phone page
- `PAGE` is the HTML stored in flash.
- Each button calls `/cmd?c=<key>`.
- Every second the page calls `/state`, which returns JSON: running, blower %, target %, battery and the log.
- `jsonEsc()` makes the log text safe to put inside JSON (escapes quotes, backslashes and new lines).
- The log box keeps scrolling to the bottom, unless you've scrolled up to read.

## setup()
1. Motor pins LOW, ESC pin LOW (no pulses), servo centred.
2. Start Serial, set up battery reading.
3. WiFi: **Chitti's own network only** (`WIFI_AP` mode, channel 6).
   - The first version also tried to join the home WiFi at the same time. While it searches for the router the ESP32 keeps changing channel, and phones then often can't see or join the Chitti network, so that part was removed.
   - `WiFi.disconnect(true)` clears any old home-WiFi attempt left over from earlier sketches. `persistent(false)` stops these settings being saved to flash.
   - `setTxPower(8.5 dBm)` lowers the radio power. That means a smaller current spike when WiFi starts (kinder to the buck supply), and the range is still plenty for one room.
   - The log line says **Chitti WiFi ON** or **FAILED**, with the address to open.
4. Start the web server.

## loop()
- Serves the phone page and reads Serial keys.
- While waiting, logs a reminder every 10 s.
- After 2 minutes, stops.
- Every 20 ms: works out the wanted pulse (target while running and past arming, otherwise 0) and moves 1 µs toward it.
- Every 1 s while running: logs time, blower %, pulse width and battery voltage.
