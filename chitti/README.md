# Chitti: a robot vacuum designed and built from zero

Chitti is a Roomba-style robot vacuum for a 1050 sq ft home with granite floors and two dogs (with long husky hair). It's designed in Fusion 360, printed in PLA on a Bambu A1 mini (84 parts), and runs on an ESP32.

<p>
  <img src="photos/chitti_front_turret.jpg" width="32%" alt="Chitti: sonar turret on the top cover">
  <img src="photos/chitti_side_rocker_switch.jpg" width="33%" alt="Chitti: side view with the power switch">
  <img src="photos/chitti_top_cover.jpg" width="33%" alt="Chitti: top cover and turret">
</p>

## See it run
Silent clips. Click a preview to open the full video.

| | | | |
|---|---|---|---|
| [![Suction test](videos/chitti_suction_module_test.gif)](videos/chitti_suction_module_test.mp4) | [![Driving](videos/chitti_drive_maya_2.gif)](videos/chitti_drive_maya_2.mp4) | [![With the dogs](videos/chitti_drive_maya.gif)](videos/chitti_drive_maya.mp4) | [![Electronics](videos/chitti_v2_electronics.gif)](videos/chitti_v2_electronics.mp4) |
| **Suction module test:** the printed blower module picking up rice | **Early Chitti driving** on the granite floor (and Maya the husky checking it out) | **Early Chitti driving** with the dogs around | **Electronics** of an earlier version running, before the suction module and top cover |

### Floor test run (a test, not the final version)
[![Floor test run with rice](videos/chitti_rice_test_run.gif)](videos/chitti_rice_test_run.mp4)

**Floor test, December 2026.**
- **Worked:** Chitti sucked up all the rice.
- **Didn't work yet:** some hair stayed stuck in a corner, and the bumpers kept it from reaching some of the trash.

Those are the next things to fix.

## Build progress
<p>
  <img src="photos/build_floor_parts_before_assembly.jpg" width="32%" alt="Printed floor parts before assembly">
  <img src="photos/build_base_during_assembly.jpg" width="32%" alt="Base during assembly">
</p>

- **Left:** the printed floor quarters before assembly. They are joined with small printed bow-tie keys (no screws in the seams), with an earlier base and its wiring behind.
- **Right:** the base during assembly: wheel pods with the N20 drive motors, the side-brush motors, the servo stand for the sonar turret, the battery cradle, and the power switch and charging jack.

## Suction test rig: measuring the pressure
<img src="photos/suction_test_rig_manometer.jpg" width="32%" align="right" alt="Suction test rig with water manometer">

Before the suction module went into the robot, each impeller and housing design was tested on a separate printed rig:
1. The blower housing is closed with a cone lid ending in a barbed spigot.
2. A clear tube runs from the spigot to a **water U-tube manometer**.
3. With the inlet sealed, the blower pulls the water up the tube. The height difference is the suction pressure: 1 cm of water = 98 Pa, so 10 cm ≈ 1 kPa.

| Set-up (100 % throttle) | Water column | Suction |
|---|---|---|
| First 70 mm open impeller | 28 cm | ≈ 2.75 kPa |
| Impeller v2 in an improved test housing | 29.5 cm | ≈ 2.89 kPa |
| Closed impeller with a seal at the eye | **35 cm** | **≈ 3.43 kPa** |

What the rig taught us:
- **The seal mattered, not the shroud.** Closing the impeller alone gained almost nothing; the seal at the impeller eye was worth about 5 cm (+17 %).
- **Speed limits sealed suction.** Sealed suction is set mainly by how fast the impeller spins (pressure grows with rpm²). The next gains therefore have to come from more motor speed, not more blades.

<br clear="right">

## What's inside

| System | Parts | Notes |
|---|---|---|
| Brain | ESP32 DevKit V1 | Phone web page with a live terminal; works without a laptop |
| Drive | 2 × N20 gear motors with encoders, TB6612 driver, 44 mm wheels | PI speed control on every wheel; heading from the gyro |
| Suction | RS2205 brushless motor + ESC, printed closed impeller and volute | Air path designed and tested in stages (open → closed impeller) |
| Side brushes | 2 × BO motors on a second TB6612 | Custom printed bristle hubs |
| Sensing | HC-SR04 sonar on an SG90 turret (±40° sweep), MPU6050 gyro, 2 bumpers through a PCF8574 I2C expander, TCRT5000 floor sensor, IR remote receiver | Sonar slows Chitti down and turns it before it touches anything |
| Power | 3S2P 18650 pack (LG MJ1, 6.8 Ah), HW-375 BMS, LM2596 5 V buck, fuse, rocker switch | Battery voltage read through a divider, calibrated against a meter |

## Firmware

| Folder | Version | What it does |
|---|---|---|
| [`firmware/chitti_v3`](firmware/chitti_v3/) | **v3.0 (current)** | Everything in v2, plus: room recognition (door tape codes + WiFi fingerprints of every network nearby); strips judged by distance driven; a bumper back-off reflex; a watchdog; I2C health checks; room data in flash with a checksum; commands matched as whole words |
| [`firmware/chitti_v2`](firmware/chitti_v2/) | v2.1 | Cleaning patterns (spiral → lanes → bounce), a 10 cm map, phone terminal, test suite, safe ESC start, encoder noise filter |
| [`firmware/chitti_v1`](firmware/chitti_v1/) | v1 | First full program |
| [`firmware/chitti_suction_10pct_2min`](firmware/chitti_suction_10pct_2min/) | test | Safe blower test: 10 % for 2 minutes, phone controlled |

Every sketch has an `_explained.md` that walks through the code function by function.

### Engineering problems solved along the way
- **Fake encoder counts:** sparks from the brush motors made ~180 000 false counts. Fixed by counting only while that wheel is being driven (plus 400 ms of coasting) and ignoring edges closer than 250 µs.
- **Left wheel, blower and brushes all dead:** the PWM auto-assign put two different frequencies on one ESP32 timer pair. Fixed by giving every output its own fixed channel: 50 Hz pair for the ESC + servo, 20 kHz pairs for the motors.
- **ESC never armed:** pulses arriving before the ESC had battery power half-powered it. The signal wire is now held LOW until the blower is first needed; then 3 s of arming, then a slow ramp.
- **False "battery low" stops:** WiFi bursts upset single ADC readings. Now 32 samples are averaged, a reading must stay low for 10 s before acting, and the scale is calibrated against a multimeter.
- **Polished granite acts like a mirror:** to the infrared floor sensor, bright tape looks the same as the shiny black granite. Door markers therefore use dark matte tape, and strips are recognised by how far Chitti drives over them (20–90 mm), so the white specks in the granite are ignored.
- **Blower vibration:** traced to impeller imbalance from the printed infill pattern, plus a motor mount that had lost 2 of its 4 pegs. Next version: solid impeller, rubber mounts, bigger bosses.

## Hardware files
- [`hardware/stl/`](hardware/stl/): every printable part. `Basic_` = PLA Basic, `Pro_` = PLA Pro (PLA+). Print settings are in the build guide.
- [`hardware/docs/BOM_Chitti_V6.xlsx`](hardware/docs/): bill of materials, assembly order and electrical list.
- [`hardware/docs/PRINT_LIST_Chitti_V6.csv`](hardware/docs/): what to print, the material and how to orient each part.
- [`hardware/docs/BUILD_GUIDE_Chitti_V6.pdf`](hardware/docs/): wiring, one connection per page. Page 2 lists the lessons for V7.
- [`images/`](images/): wiring sheets and CAD views.
- [`tools/wiring_sheets.py`](tools/): Python that draws the wiring sheets from the CAD coordinates.

## Where it started: Mapper, the prototype
Before Chitti, a small test robot learned to drive straight, count wheel turns and "see" with a sonar radar. What it taught us shaped Chitti's motors, drivers and sensing. **[Mapper prototype →](mapper-prototype/)**

## Lessons for the next version (V7)
1. Plan wire channels and clips from day one; label every bundle.
2. Group the electronics close together: shorter wires, less weight.
3. Clamp the floor base harder: bolted seams, fewer press-fit keys.
4. Keep all wiring clear of the lid and its hinge pins.
5. Rubber-mount the blower. Print the impeller solid or with concentric infill, because the infill pattern unbalances it, then balance it.
6. Bigger, stronger bosses for the motor mount.
7. Plug connectors between the motor and the ESC; a side slot in any part that wires pass through, so parts can be swapped without cutting wires.

## Status
- ✅ Body printed and assembled; all motors, suction, bumpers, sonar turret, gyro, WiFi and the phone terminal work.
- ✅ Firmware v3: room recognition, reflexes, health monitoring.
- 🔄 Calibrating the door markers on the real floor, then teaching each room its WiFi.
- ⏭️ Next: autonomous sonar mapping of each room, then returning to a charging dock.
