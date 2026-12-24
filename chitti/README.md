<div align="center">

# Chitti: an autonomous robot vacuum, designed and built from scratch

<img src="images/chitti_banner.png" width="100%" alt="Chitti: CAD model, the built robot and a floor test">

**ESP32 · C++ firmware (~2,000 lines) · Fusion 360 · 84 printed parts · 3S Li-ion · closed-loop motor control · WiFi room recognition**

</div>

Chitti is a Roomba-style robot vacuum I designed, printed, wired and programmed myself for a 1,050 sq ft home. It had to cope with:
- polished black granite floors;
- long dog hair;
- a tight budget.

Every subsystem is my own work: the mechanical design, the air path, the electronics, the power system and the firmware. Each one was checked with measurements before it went into the robot.

## At a glance

| Spec | Chitti V6 |
|---|---|
| **Size** | 267 × 259 mm footprint (with bumpers), 87 mm tall body, 120 mm to the top of the sonar turret |
| **Structure** | 84 printed parts in PLA and PLA+. Every part fits a 180 × 180 mm print bed; the largest is 178.6 mm |
| **Suction** | up to **3.4 kPa sealed (35 cm of water)** on the test rig. RS2205 brushless motor, 30 A ESC, printed closed impeller Ø70 |
| **Drive** | 2 × N20 encoder gearmotors, 44 mm wheels, 210.6 mm track. PI + feed-forward speed control at 50 Hz, gyro heading hold |
| **Sensing** | HC-SR04 sonar on a servo turret (±40° sweep), MPU6050 gyro, wheel encoders, 2 bumper switches over I²C, TCRT5000 floor sensor, IR remote, battery voltage |
| **Power** | 3S2P LG MJ1 18650 pack: 10.8 V nominal, 6.8 Ah, ≈ 73 Wh. 20 A BMS, T6.3 A fuse, 5 V buck regulator |
| **Firmware** | ESP32, Arduino C++. Phone web page with a live terminal; settings and room data in flash with checksums; 8 s task watchdog |
| **Status** | Drives, senses and picks up debris; floor test done. Now calibrating door markers and teaching rooms; autonomous mapping is next |

## See it run
Silent clips; click a preview to open the full video.

<a href="videos/chitti_rice_test_run.mp4"><img src="videos/chitti_rice_test_run.gif" width="100%" alt="Floor test run with rice"></a>

**Floor test, December 2026 (a test, not the final version).** Top cover off, rice scattered on granite.
- **Worked:** Chitti picked up all the rice.
- **Didn't work yet:**
  - hair stayed stuck in a corner;
  - the bumpers kept it from reaching some of the debris.

Both are on the fix list below.

<table>
<tr>
<td width="25%" align="center"><a href="videos/chitti_suction_module_test.mp4"><img src="videos/chitti_suction_module_test.gif" width="100%" alt="Suction module test"></a></td>
<td width="25%" align="center"><a href="videos/chitti_drive_maya_2.mp4"><img src="videos/chitti_drive_maya_2.gif" width="100%" alt="Driving on granite"></a></td>
<td width="25%" align="center"><a href="videos/chitti_drive_maya.mp4"><img src="videos/chitti_drive_maya.gif" width="100%" alt="Driving with the dogs around"></a></td>
<td width="25%" align="center"><a href="videos/chitti_v2_electronics.mp4"><img src="videos/chitti_v2_electronics.gif" width="100%" alt="Electronics running"></a></td>
</tr>
<tr>
<td align="center"><b>Suction module</b> picking up rice before it went into the robot</td>
<td align="center"><b>Early drive test</b> on the granite floor</td>
<td align="center"><b>Early drive test</b> with the dogs around</td>
<td align="center"><b>Electronics</b> of an earlier version, running</td>
</tr>
</table>

## Mechanical design

<img src="images/cad_inside_annotated.png" width="100%" alt="Chitti CAD with the top cover removed, annotated">

<details open>
<summary><b>Exploded view</b></summary>
<p align="center"><img src="images/cad_exploded.png" width="100%" alt="Chitti exploded view"></p>
</details>

**Designed for 3D printing:**
- **Prints on a small printer.** Every part is under 180 mm. The body is split into 4 floor quarters and 4 cover quarters, joined with printed bow-tie keys (no screws in the seams).
- **Fits tuned from measurements, not guesses.** The printed side keys were loose: I measured 0.35 mm per side, offset the key faces by 0.22 mm and got 0.13 mm. The press-fit keys went from a 0.14 mm gap to 0.07 mm. Each change is recorded in the BOM revision log.
- **Air-path parts print without supports,** because support scars would roughen the airflow surfaces.
- **The bin lid latches were checked by sweeping their full motion in CAD,** not just at the closed position. They swing on a printed Ø4 mm hinge pin. The sweep gave:
  - 0.15 mm clamp when closed;
  - a 0.6 mm click peak at 3–4°;
  - free swing from 12°;
  - first contact with the roof at 30°.
- **Wire management is part of the design:** side channels with 34 wire-exit slots, wire bridges over the drive motors, and room for 2.5 mm of solder pins under every board.
- **Revision control.** Every CAD change gets a line in the BOM revision log (revisions A to C.18 over 10 days). Part numbers (`CH6-P-###` printed, `-E-` electronics, `-M-` bought, `-H-` screws, `-C-` consumables) are never reused.

## Air path and suction testing

<img src="images/cad_airpath_section.png" width="100%" alt="Section through the air path">

**Nozzle design** (flows are estimates):
- The open nozzle box had about 1,400 mm² of gap to the floor. Narrowing the lips to 1.5–3 mm cut it to about 575 mm², which raises the inlet air speed from about 3.6 to about 8.7 m/s at 5 L/s.
- The lip edges are chamfered so the air enters through a converging gap instead of a sharp edge, which avoids a vena contracta.
- **Exhaust:** the riser exit was widened from 352 to 484 mm². This cuts the estimated exit loss (½ρV²) at 8 L/s from 310 to 165 Pa.

### Test rig
<table>
<tr>
<td valign="top">

Every impeller and housing was measured on a printed rig before it went into the robot:
1. A cone lid with a barbed spigot seals the blower inlet.
2. A clear tube runs from the spigot to a **water U-tube manometer**.
3. The water column height is the sealed suction: 1 cm of water ≈ 98 Pa.

| Set-up (inlet sealed) | Water column | Suction |
|---|---|---|
| 70 mm open impeller, 80 % throttle (3 runs) | 23.1 / 23.4 / 23.3 cm | ≈ 2.3 kPa |
| 70 mm open impeller, 100 % | 28 cm | ≈ 2.75 kPa |
| Impeller v2 in an improved housing, 100 % | 29.5 cm | ≈ 2.89 kPa |
| Closed impeller, 0.5 mm running gap at the eye | **35 cm** | **≈ 3.43 kPa** |
| Same impeller with the eye neck cut off | 30 cm | ≈ 2.94 kPa |
| Closed impeller with a 1.25 mm eye gap | 30.5 cm | ≈ 2.99 kPa |

</td>
<td width="27%" valign="top"><img src="photos/suction_test_rig_manometer.jpg" width="100%" alt="Suction test rig with a water manometer"></td>
</tr>
</table>

**What the data said:**
- **Full throttle was voltage-limited.** Going from 80 % to 100 % throttle raised the pressure only 1.20×. The fan law (pressure ∝ rpm²) predicts 1.56× if the speed followed the throttle, so the speed rose only about 10 %. The motor (speed ≈ KV × volts under load) was limited by sagging old cells, which led to the new 3S2P LG MJ1 pack.
- **The gap at the impeller eye matters most.** A 0.5 mm gap gave 35 cm. A 1.25 mm gap, or no neck at all, gave 30–30.5 cm. A shroud alone doesn't help if air leaks back around the eye.
- **Not fully isolated.** The 35 cm run also used an older housing top, and the supply voltage wasn't logged: a 7 % change in speed is worth about 5 cm. A controlled re-run with logged voltage is on the list.

## Electronics and power

```mermaid
flowchart TB
    subgraph PWR["Power"]
        BAT["3S2P Li-ion pack<br/>LG MJ1, 10.8 V, 6.8 Ah"] --> BMS["3S BMS, 20 A"]
        CHG["12.6 V CC/CV charger"] -.-> BMS
        BMS --> FUSE["T6.3 A slow-blow fuse"] --> SW["2-pole rocker switch"] --> BUS["12 V bus<br/>feeds the ESC and both TB6612s"]
        BUS --> BUCK["LM2596 buck, 5 V"]
    end
    BUCK --> ESP["ESP32<br/>firmware v3"]
    SON["HC-SR04 sonar<br/>echo via 5 V to 3.3 V divider"] --> ESP
    IMU["MPU6050 gyro"] -->|"I²C bus 0"| ESP
    BMP["2 × bumper switches"] --> PCF["PCF8574 I/O expander"] -->|"I²C bus 1"| ESP
    FLR["TCRT5000 floor sensor"] -->|"analog"| ESP
    IRR["IR remote receiver"] --> ESP
    ESP -->|"50 Hz PWM"| ESC["30 A ESC"] --> BLDC["RS2205 blower motor<br/>closed impeller"]
    ESP -->|"20 kHz PWM"| TBA["TB6612 driver A"] --> WHL["2 × N20 gearmotors<br/>with encoders"]
    WHL -.->|"encoder interrupts"| ESP
    ESP -->|"20 kHz PWM"| TBB["TB6612 driver B"] --> BRU["2 × side-brush motors"]
    ESP -->|"50 Hz PWM"| SRV["SG90 turret servo"]
    ESP -.->|"WiFi"| PH["Phone page<br/>and room scans"]
```

- **Every power part is checked against what the robot asks of it.** The BOM has an electrical ratings sheet. For example, the TB6612 motor drivers are rated to 13.5 V and a full pack is 12.6 V, so the bus must never run higher. The T6.3 A slow-blow fuse survived 10 one-minute runs at full blower power.
- **PWM timers are planned, not auto-assigned.**
  - ESC + servo share a 50 Hz timer pair.
  - The wheels and the side brushes each get a 20 kHz pair, above hearing, so the motors don't whine.
- **Battery sensing:** a 100k / 33k divider brings 12.6 V down to 3.13 V at the ADC. Readings are averaged over 32 samples and calibrated against a multimeter.
- **Wiring sheets:** four sheets (power, wheels and brushes, sensors, turret and blower) are drawn by a [Python script](tools/wiring_sheets.py) from the part positions in the CAD:
  - [sheet 1](images/Chitti_wiring_sheet1_power_v2.png)
  - [sheet 2](images/Chitti_wiring_sheet2_wheels_brushes.png)
  - [sheet 3](images/Chitti_wiring_sheet3_sensors.png)
  - [sheet 4](images/Chitti_wiring_sheet4_turret_blower.png)

## Firmware

| Folder | Version | What it adds |
|---|---|---|
| [`firmware/chitti_v3`](firmware/chitti_v3/) | **v3.0 (current)** | Room recognition (door tape codes + WiFi fingerprints), floor strips measured by distance driven, bumper back-off reflex, watchdog, I²C health checks, room data in flash with checksums, whole-word command parser |
| [`firmware/chitti_v2`](firmware/chitti_v2/) | v2.1 | Cleaning patterns (spiral → lanes → bounce), a 10 cm grid map, phone terminal, self-test suite, safe ESC start, encoder noise filter |
| [`firmware/chitti_v1`](firmware/chitti_v1/) | v1 | First full program: wheel speed control, gyro, sonar sweep, IR remote |
| [`firmware/chitti_suction_10pct_2min`](firmware/chitti_suction_10pct_2min/) | test | Safe blower test: 10 % for 2 minutes, phone controlled |

Every sketch has an `_explained.md` that walks through the code function by function.

### How it behaves

```mermaid
stateDiagram-v2
    [*] --> Idle : boot and self-checks
    Idle --> Cleaning : start from phone, IR remote or serial
    Idle --> Manual : hold-to-drive pad
    Idle --> Teach : record a WiFi spot
    state Cleaning {
        [*] --> Spiral
        Spiral --> Lanes : obstacle or 90 s
        Lanes --> Bounce : boxed in or stuck
        Bounce --> Lanes : timer ends
    }
    Cleaning --> Done : 25 min or battery low
    Cleaning --> Error : stuck 3 times or bumper board lost
```

Manual, Teach, Done and Error all return to Idle.

- **Wheel speed control:** a 50 Hz loop per wheel. PWM = feed-forward × target + Kp × error + Ki × ∫error.
  - The feed-forward comes from the measured top speed: full PWM ≈ 320 mm/s.
  - The integral is clamped so a blocked wheel can't wind it up.
  - The gyro holds the heading on straight lanes.
- **Everything is non-blocking:** motion, sonar sweep, WiFi scans and the web server all run from one loop, with no `delay()` in the control path.

### Room recognition
1. **Teach:** drive the robot to the entry and the 4 corners of each room.
   - At each spot it takes 3 WiFi scans, turning 120° between them.
   - It keeps the networks seen in at least 2 of the 3 scans (the strongest 16).
2. **Match:** each new scan is compared with every taught spot using a weighted RMS of the signal-strength differences.
   - A missing network counts as −95 dBm.
   - Each difference is capped at 20 dB, so one odd router can't swing the result.
3. **Door codes:** dark tape strips at the doorways (for example 1 strip for one bedroom and 2 for the other).
   - The floor sensor counts strips by encoder distance: only marks 20–90 mm long count.
   - So the white specks in the granite are ignored, and so are long patches.
4. **Decide:**
   - Crossing a door code biases the match by 4 dB.
   - A WiFi-only room change needs a 3 dB margin twice in a row.
   - A scan worse than 12 dB from everything matches no room.
5. **Store:** 8 room slots in flash, each with an FNV-1a checksum. `export` prints them as text for backup.

In a simulated test, the same spot scored 3.0 dB and a different room 16.9 dB: a clear margin.

### Reliability
- **Watchdog:** an 8 s task watchdog, and the reason for the last restart is reported at boot.
- **Sensor health:**
  - If the gyro misses 50 reads in a row, the robot falls back to wheel-encoder heading and `g` re-initialises the gyro.
  - If the bumper board misses 25 reads, cleaning stops, because driving without bumpers isn't safe.
- **Bumpers:** debounced over two reads (40 ms). Any new press outside cleaning backs the robot off 50 mm at once.
- **Battery protection:** cleaning stops if the battery stays below 10.8 V (3.6 V per cell) for 10 s.
- **Tested off the robot:** the firmware is compiled on a PC against stub Arduino headers and run against simulated sensors before it goes on the hardware. For example:
  - 2 strips → code 2;
  - granite specks are ignored;
  - a long patch is rejected.

## Engineering problems solved

| Symptom | Root cause | Fix |
|---|---|---|
| ~180,000 false encoder counts | Sparks from the brushed motors induced edges on the encoder lines | Count only while that wheel is driven (+400 ms coast) and reject edges closer than 250 µs |
| Left wheel, blower and side brushes all dead | Auto-assigned PWM channels put a 50 Hz and a 20 kHz signal on the same ESP32 timer | A fixed channel plan: a 50 Hz pair (ESC + servo) and 20 kHz pairs for the motors |
| ESC never armed | PWM pulses back-powered the ESC before it had battery power | Hold the signal LOW until the blower is needed, then 3 s of arming and a slow ramp |
| False "battery low" stops | WiFi current bursts upset single ADC readings | 32-sample average, a 10 s persistence check, scale calibrated against a multimeter |
| `GYRO LOST` mid-run | The blower pulled a nearly empty pack below 10 V | A failed read no longer counts as a reading: the robot falls back to wheel heading and can re-initialise the gyro in the field |
| Door tape not detected | Polished granite saturates the IR sensor: 155–212 mV for the floor vs 142 mV for yellow tape | Dark matte tape, a calibration that refuses less than 150 mV of contrast, and strips judged by length |
| Blower vibration | Impeller imbalance from the printed infill pattern, and a motor cup resting on 2 of its 4 pegs | Next version: solid or concentric-infill impeller, balanced; rubber mounts; bigger bosses |
| Loose printed keys | The pockets rebuilt in a CAD change came out 0.35–0.38 mm too wide per side | Measured the gaps and offset the key faces by 0.22–0.25 mm, giving 0.13 mm per side |

## Build progress
<p>
  <img src="photos/build_floor_parts_before_assembly.jpg" width="32%" alt="Printed floor parts before assembly">
  <img src="photos/build_base_during_assembly.jpg" width="32%" alt="Base during assembly">
  <img src="photos/chitti_front_turret.jpg" width="32%" alt="Finished robot with the sonar turret">
</p>

1. Printed floor quarters before assembly, joined by bow-tie keys.
2. The base during assembly: wheel pods with the N20 motors, side-brush motors, the turret servo stand, the battery cradle, the power switch and the charge jack.
3. The finished robot with its sonar turret.

## Hardware files
- [`hardware/stl/`](hardware/stl/): all 84 printable parts. The file name starts with the filament: `Basic_` = PLA, `Pro_` = PLA+.
- [`hardware/docs/BOM_Chitti_V6.xlsx`](hardware/docs/): six sheets:
  - a README sheet;
  - the part-numbered BOM;
  - the print list (orientation, supports, estimated grams);
  - the assembly checklist;
  - the electrical ratings check, with a run-time calculator;
  - the revision log.
- [`hardware/docs/PRINT_LIST_Chitti_V6.csv`](hardware/docs/): what to print, in which material, and which side down.
- [`hardware/docs/BUILD_GUIDE_Chitti_V6.pdf`](hardware/docs/): the build guide, one connection per page. Page 2 lists the lessons for the next version.
- [`images/`](images/): CAD renders and wiring sheets.

## Lessons for the next version (V7)
1. Plan wire channels and clips from day one, and label every bundle.
2. Group the electronics closer together: shorter wires, less weight.
3. Clamp the floor quarters harder: bolted seams, fewer press-fit keys.
4. Keep every wire clear of the lid and its hinge pins.
5. Rubber-mount the blower. Print the impeller solid or with concentric infill, then balance it.
6. Make the motor-mount bosses bigger and stronger.
7. Use plug connectors between the motor and the ESC, and add side slots where wires pass, so any part can be swapped without cutting a wire.

## Status and next steps
- ✅ Body printed and assembled. All motors, suction, bumpers, the sonar turret, the gyro, WiFi and the phone terminal work.
- ✅ Firmware v3: room recognition, reflexes, health monitoring.
- 🔄 Calibrating the door markers on the real floor, then teaching each room its WiFi.
- ⏭️ Autonomous sonar mapping of each room, then a charging dock the robot returns to by itself.

## Where it started: Mapper, the prototype
Before Chitti, a small test robot learned to drive straight, count wheel turns and "see" with a sonar radar. What it taught shaped Chitti's motors, drivers and sensors. **[Mapper prototype →](mapper-prototype/)**
