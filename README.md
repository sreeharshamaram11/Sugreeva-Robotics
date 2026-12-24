<div align="center">

# Robotics & Mechatronics Projects

**Sri Harsha Vardhan Reddy Maram**: mechanical engineer working across mechanical design, controls and embedded firmware

![ESP32 / ESP8266](https://img.shields.io/badge/ESP32%20%7C%20ESP8266-E7352C?logo=espressif&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-Arduino-00599C?logo=cplusplus&logoColor=white)
![Fusion 360](https://img.shields.io/badge/Fusion%20360-CAD-FF6B00?logo=autodesk&logoColor=white)
![3D printing](https://img.shields.io/badge/3D%20printing-FDM-5BA745)
![Python](https://img.shields.io/badge/Python-tools-3776AB?logo=python&logoColor=white)
![License: MIT](https://img.shields.io/badge/License-MIT-blue)

<img src="chitti/images/chitti_banner.png" width="100%" alt="Chitti: CAD model, built robot and floor test">

</div>

I led two machines from idea to working hardware: the CAD, the 3D-printed mechanics, the electronics and power, the firmware, and the test rigs that prove they work.

Each one is documented the way a product would be:
- requirements;
- a part-numbered bill of materials with a revision log;
- wiring diagrams;
- measured test data;
- the lessons that feed the next version.

## Projects

<table>
<tr>
<td width="46%" valign="top">
<a href="chitti/"><img src="chitti/videos/chitti_rice_test_run.gif" width="100%" alt="Chitti floor test"></a>
</td>
<td valign="top">

### [Chitti: autonomous robot vacuum →](chitti/)
A robot vacuum for a home with polished granite floors and two long-haired dogs.
- **Mechanical:** 84 printed parts designed in Fusion 360 (each fits a 180 mm print bed), with a printed blower: closed impeller, volute and sealed air path.
- **Suction:** up to **3.4 kPa** (35 cm of water), measured on a water-manometer test rig I built.
- **Control:** per-wheel PI speed control with feed-forward, gyro heading hold, a sonar turret, bumpers with a back-off reflex.
- **Localisation:** room recognition from WiFi signal fingerprints plus floor tape codes.
- **Firmware:** ESP32, about 2,000 lines of C++, with a watchdog, sensor health checks and checksummed data in flash.

</td>
</tr>
<tr>
<td width="46%" valign="top">
<a href="mister/"><img src="mister/wiring/mister_wiring_full.png" width="100%" alt="Garden Mister wiring diagram"></a>
</td>
<td valign="top">

### [Garden Mister: WiFi pump controller that can't run dry →](mister/)
An ESP8266 controller for a 12 V misting pump with 20 nozzles over the garden.
- **Control:** phone page, push button or serial commands, with a safety timer that always stops the pump.
- **Dry-run protection:** an ultrasonic water-level sensor with median filtering and hysteresis.
- **Fail-safe:** a dead or disconnected sensor locks the pump off.
- **Testing:** the firmware was checked against a simulated tank before it ran on hardware.
- **Enclosure:** printed and screwless (hinge pin and snap latches). The supply and pump jacks are on opposite walls, so they can't be mixed up.

</td>
</tr>
</table>

## What these projects show

| Skill | Where to see it |
|---|---|
| **Mechanical design for manufacturing** | 84-part FDM assembly, fits tuned from measured gaps (0.35 → 0.13 mm per side), printed hinge latches checked by sweeping their motion, support-free air-path parts: [Chitti design](chitti/README.md#mechanical-design) |
| **Air path and fluid design** | closed impeller, volute and nozzle, developed on a manometer rig from 2.75 to 3.43 kPa: [suction testing](chitti/README.md#air-path-and-suction-testing) |
| **Controls** | PI + feed-forward wheel speed loop, gyro heading hold, debouncing and hysteresis, fail-safe interlocks: [firmware](chitti/README.md#firmware) |
| **Embedded C++** | about 5,200 lines on ESP32 / ESP8266: non-blocking state machines, interrupt encoders with noise filtering, PWM timer planning, I²C, flash storage with checksums, watchdog |
| **Sensing and signal processing** | median filters, encoder-measured floor strip detection, WiFi fingerprint matching (weighted RMS of signal strengths): [room recognition](chitti/README.md#room-recognition) |
| **Electronics and power** | 3S Li-ion with BMS and fusing, an electrical derating table, buck regulation, motor drivers, ESC, level shifting: [system architecture](chitti/README.md#electronics-and-power) |
| **Test and validation** | purpose-built test rigs, firmware run against simulated sensors on a PC, root-cause analysis of every field failure: [problems solved](chitti/README.md#engineering-problems-solved) |
| **Documentation** | build guide, part-numbered BOM with revision log, wiring sheets generated from CAD coordinates, a line-by-line walkthrough for every program |

## How I work
1. **Requirements first:** floor type, debris, area, budget and what must never happen (running dry, driving blind).
2. **Prototype to learn:** a cheap test robot ([Mapper](chitti/mapper-prototype/)) settled the motors, drivers and sensors before the real design.
3. **Design, print, measure:** fit-test prints, then dimensions corrected from real measurements, since printed parts shrink.
4. **Test on rigs:** each change is measured, and conclusions say what was and wasn't isolated.
5. **Record everything:** every CAD change gets a BOM revision line, every program gets a walkthrough, and every version ends with a lessons list.

## About me
I'm a mechanical engineer: M.S. in Mechanical Engineering from Texas A&M University, M.Tech in Thermal Engineering from NIT Rourkela and B.E. in Mechanical Engineering from Osmania University.

Industry experience:
- **Control systems** at TekDallas: control logic for automated fluid dispensing and mixing, sensor integration, loop tuning and on-site commissioning.
- **EV powertrain design release** at Canoo: DVP&R, DFMEA/PFMEA, a Simulink/Simscape thermal model with 95 % test correlation, and supplier PPAP.
- **Subsea structural and thermal analysis** at TechnipFMC, to NORSOK and ASME VIII Div 2.

**Tools:** Fusion 360, NX, SolidWorks, Creo, CATIA, ANSYS, MATLAB/Simulink, Python and C/C++.

**Open to roles in:** robotics, mechatronics, controls and product development.

**Contact:** [sreeharsha.maram11@gmail.com](mailto:sreeharsha.maram11@gmail.com)

## Repository layout
```
chitti/                    robot vacuum
├── firmware/              ESP32 sketches (v1 → v3) + a walkthrough for each
├── hardware/stl/          all 84 printable parts
├── hardware/docs/         BOM, print list, build guide
├── images/                CAD renders, wiring sheets
├── photos/  videos/       build photos, test clips
└── mapper-prototype/      the test robot that came first
mister/                    garden mister: firmware, wiring diagrams, videos
```

**Running the firmware:**
1. Install the Arduino IDE with the ESP32 or ESP8266 board package.
2. Copy `secrets_example.h` to `secrets.h` and put your WiFi name and password in it. `secrets.h` is git-ignored.
3. Upload.

Videos are silent clips; click a preview to open the full video.

## License
MIT: see [LICENSE](LICENSE).
