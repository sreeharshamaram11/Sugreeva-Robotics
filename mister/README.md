<div align="center">

# Garden Mister: a WiFi plant mister that can't run dry

**ESP8266 · C++ · relay-switched 12 V pump · ultrasonic level sensing · fail-safe interlock · screwless printed enclosure**

</div>

<table>
<tr>
<td width="50%" align="center"><a href="videos/mister_prototype_bench.mp4"><img src="videos/mister_prototype_bench.gif" width="250" alt="Bench prototype"></a></td>
<td width="50%" align="center"><a href="videos/mister_box_running.mp4"><img src="videos/mister_box_running.gif" width="250" alt="Mister in its printed box"></a></td>
</tr>
<tr>
<td align="center"><b>Bench prototype:</b> the ESP8266 switches the relay. The blue light stays on while the pump runs, and the 10 s test timer stops it by itself.</td>
<td align="center"><b>In its printed box:</b> switched on, the box light shows the pump is running, and it stops by itself after the test time.</td>
</tr>
</table>

A 12 V diaphragm pump sprays a fine mist over the garden through 20 fogger nozzles. An ESP8266 switches the pump through a relay, from a phone page, a push button or the Serial Monitor, and a safety timer always turns it off.

**Version 2** adds an ultrasonic water-level sensor on the tank:
- the pump stops before the tank runs dry;
- it stays locked until the tank is refilled.

The level check is fail-safe: if the sensor stops answering, the pump locks off too.

## At a glance

| Spec | Garden Mister v2 |
|---|---|
| **Controller** | ESP8266 NodeMCU, about 540 lines of C++ ([code](firmware/garden_mister_esp8266/garden_mister_esp8266.ino), [walkthrough](firmware/garden_mister_esp8266/garden_mister_explained.md)) |
| **Pump and nozzles** | 12 V, 3.5 A diaphragm pump and 20 low-pressure foggers: about 4.4 bar and 2.45 L/min together |
| **Inputs** | phone web page, debounced push button, serial commands. All go through one `setPump()` function, so they behave the same and every switch is logged |
| **Safety** | 3-minute auto-off; a water-level interlock with hold times (2 s to stop, 3 s to restart) and 3 cm of hysteresis; sensor fault → pump locked |
| **Level sensing** | HC-SR04 pinged 10 times a second, median of the last 5, valid range 3–250 cm; tank settings saved in EEPROM with a checksum |
| **Enclosure** | printed and screwless: a hinge pin, 2 cantilever snap latches and 15 snap-in wire clips |

### Water-level interlock

```mermaid
stateDiagram-v2
    [*] --> Starting : power on or sensor re-enabled
    Starting --> OK : level above min for 1 s
    Starting --> Low : level below min for 1 s
    OK --> Low : below min for 2 s
    Low --> OK : at least min + 3 cm for 3 s
    OK --> Fault : no good reading for 3 s
    Low --> Fault : no good reading for 3 s
    Starting --> Fault : no good reading for 3 s
    Fault --> Starting : good readings again
```

The pump can run only in **OK**. In **Low** and **Fault** it is switched off and locked, and the board LED shows why: slow blink = tank low, fast blink = sensor fault.

## What it does
- **3 ways to switch it:**
  - the phone web page (ON / OFF);
  - a push button (debounced: one press = toggle);
  - typing `on` / `off` in the Serial Monitor.
- **One function switches the relay** (`setPump`), so every input behaves the same way and logs who switched it.
- **Safety auto-off:** however it was turned on, the pump stops after 3 minutes (10 s for bench tests).
- **Dry-run protection (v2):**
  - water below the minimum for 2 s → pump off and locked;
  - unlocked only when the water is 3 cm higher for 3 s;
  - sensor not answering for 3 s → pump off and locked.
- **Phone page:** shows the water level in cm and %, with a red warning box when the tank is low or the sensor has a problem. It refreshes itself every 3 s.
- **The board's LED shows the state without a phone:** solid = pumping, slow blink = tank low, fast blink = sensor fault.
- **WiFi is optional:** if it isn't found within 15 s, the mister runs on the button and Serial and keeps reconnecting in the background.

## Hardware

| Part | Job |
|---|---|
| ESP8266 NodeMCU | the brain: WiFi, phone page, all the logic |
| Relay module (HW-482) | switches the pump's +12 V (active-HIGH, signal on D1) |
| Pump EARTH 5002 | 12 V, 3.5 A diaphragm pump, 5 L/min open flow, 7 bar cut-off |
| 20 × low-pressure fogger nozzles | about 4.4 bar and 2.45 L/min together; a 3-minute run uses about 7.4 L |
| Hub board (perfboard) | 5 A fuse, buck converter 12 V → 5 V, capacitor, flyback diode across the pump |
| HC-SR04 ultrasonic sensor (**new**) | measures the distance from the tank lid down to the water |
| 1 kΩ + 2 kΩ resistors (**new**) | turn the sensor's 5 V ECHO signal into 3.3 V for the ESP8266 |
| 12 V 5 A adapter, rocker switch, 2 DC jacks | power in, master on/off, pump out |

## Wiring

The whole system (new parts on a yellow background):

![Complete wiring](wiring/mister_wiring_full.png)

The new water-level sensor only, step by step, with the checks to do **before** soldering:

![Water-level sensor wiring](wiring/mister_wiring_level_sensor.png)

Where the sensor goes on the tank, and what the `tank`, `full` and `min` settings mean:

![Tank set-up](wiring/mister_tank_sensor_setup.png)

| From | To | Wire |
|---|---|---|
| Adapter + | DC jack centre → rocker switch → hub "12 V in" | +12 V |
| Adapter − | DC jack outer → hub "GND in" | GND |
| Hub +5 V / GND | NodeMCU VIN / GND | +5 V, GND |
| Hub +5 V / GND | Relay + / − | +5 V, GND |
| NodeMCU D1 | Relay S | signal |
| Hub +12 V | Relay COM | +12 V |
| Relay NO | Pump jack + (pump red) | switched +12 V |
| Hub GND | Pump jack − (pump green) | GND |
| **Sensor VCC** | **Hub +5 V** | +5 V |
| **Sensor GND** | **Hub GND** | GND |
| **Sensor TRIG** | **NodeMCU D5** | signal |
| **Sensor ECHO** | **1 kΩ → D6 pad (2 kΩ from D6 pad to GND) → NodeMCU D6** | signal, 5 V → 3.3 V |

The drawings are made by [`tools/draw_mister_wiring.py`](tools/draw_mister_wiring.py), so they can be regenerated after any change.

## Firmware: [`firmware/garden_mister_esp8266`](firmware/garden_mister_esp8266/)
- **Board:** NodeMCU 1.0 (ESP-12E). No extra libraries: WiFi, web server and EEPROM come with the ESP8266 board package.
- **Before uploading:** copy `secrets_example.h` to `secrets.h` and put your WiFi in it.
- **How it works:** [`garden_mister_explained.md`](firmware/garden_mister_esp8266/garden_mister_explained.md) walks through every function, how the level filtering and lock-out work, and how the code was tested.

**Setting up the tank** (Serial Monitor, 115200 baud):

| Command | Does |
|---|---|
| `level` | shows the distance, water depth, % and settings |
| `empty` (or `tank 40`) | with the tank empty: saves the distance from the sensor to the bottom |
| `full` | with the tank full: saves the full level (for the %) |
| `min 5` | the pump stops below 5 cm of water |
| `on` / `off` | pump on / off |
| `sensor off` | bench testing without a sensor (no dry-run protection!) |

**How the water level is kept reliable:**
- a ping every 0.1 s, and the **median of the last 5** is used, so splashes and odd echoes are ignored;
- a 2 s hold before stopping;
- a 3 cm gap before restarting (hysteresis), so a level sitting right at the limit can't switch the pump on and off;
- a missing or dead sensor **locks** the pump instead of letting it run blind;
- tank settings are saved in flash with a checksum.

**Tested on a simulated tank** before going on the hardware:
- the pump stopped 2.1 s after the water crossed the minimum;
- 60 s of noisy readings just above the limit caused no false stop;
- a dead sensor locked the pump within 3–4 s.

## Electronics box (printed, revision D)
- Base 125 × 114 × 38 mm. The lid swings on a printed hinge pin with a barbed cap and closes with 2 printed cantilever snap latches. No screws.
- The perfboard holder was reverse-engineered from the version that fitted: a 77.0 × 51.8 mm pocket for a 76.7 × 51.4 mm board.
- The relay and NodeMCU sit on printed pins through their mounting holes (pin Ø = hole Ø − 0.35 mm).
- 15 snap-in wire clips, each kept ≥ 3 mm from standoffs and connectors.
- The 12 V input jack and the pump output jack are on **opposite walls**, so the supply can't be plugged into the pump socket.
- The rocker switch is the master 12 V switch: it cuts the buck converter, the ESP8266 and the relay together.

## Garden layout
- One continuous 8 mm PVC line at 2 m height, snaking over a 5 × 5 m planting area in 4 rows, 1.25 m apart.
- 5 foggers per row, 1 m apart, each with an anti-drip valve.
- The line is clipped to a taut wire along each row, because water-filled hose sags.

## Design lessons recorded
1. Parts that only touch face-to-face make a broken (non-watertight) union. Every feature must overlap what it joins by 0.3–0.6 mm.
2. A gap narrower than one extrusion width (0.4 mm) isn't a gap: the slicer fills it.
3. Box hinge: put the pin axis outside the wall and at or above its top edge, then sweep the lid through its full opening to prove it clears.
4. A safety sensor must fail **safe**: if it stops answering, the machine stops.
