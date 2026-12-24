# Sugreeva Robotics

Robots and automation built from scratch in Warangal, India by **Sri Harsha Vardhan Reddy Maram**, a mechanical engineer working in controls and robotics.

Everything here is designed in Fusion 360, 3D printed on a Bambu A1 mini, wired by hand and programmed on the ESP32 / ESP8266. Where possible it reuses parts already at home and buys only what can't be reused. The long-term goal is in-house automated machines, starting with hybrid CNC and multi-axis 3D printing, built entirely in India.

---

## 1. Chitti: autonomous room-cleaning robot

<p>
  <img src="chitti/photos/chitti_front_turret.jpg" width="31%" alt="Chitti with its sonar turret">
  <img src="chitti/photos/chitti_top_cover.jpg" width="33%" alt="Chitti top cover">
  <a href="chitti/videos/chitti_suction_module_test.mp4"><img src="chitti/videos/chitti_suction_module_test.gif" width="18%" alt="Suction test"></a>
  <a href="chitti/videos/chitti_drive_maya_2.mp4"><img src="chitti/videos/chitti_drive_maya_2.gif" width="15%" alt="Chitti driving"></a>
</p>

A Roomba-style robot vacuum designed and built from zero for a granite-floored home with two dogs.
- **Body:** 84 printed parts.
- **Suction:** a brushless blower with a printed closed impeller and volute, tested on a printed rig with a water manometer: up to 35 cm of water (≈ 3.4 kPa) sealed suction.
- **Sensing:** a sonar turret that sweeps ±40°, gyro + wheel-encoder position tracking, bumpers, and a floor sensor.
- **Room recognition:** reads door tape codes and compares a WiFi "fingerprint" of every network it can hear.
- **Firmware:** a watchdog, saved calibration and health checks.

**[Go to Chitti →](chitti/)** (code, STL files, BOM, build guide, wiring, videos, and the Mapper prototype that came first)

---

## 2. Garden Mister: WiFi plant mister that can't run dry

<p>
  <a href="mister/videos/mister_box_running.mp4"><img src="mister/videos/mister_box_running.gif" width="18%" alt="Mister running"></a>
  <img src="mister/wiring/mister_wiring_full.png" width="70%" alt="Garden Mister wiring">
</p>

An ESP8266 and a relay drive a 12 V diaphragm pump feeding 20 fogger nozzles over the garden. You switch it from a phone page, a button or the Serial Monitor, and a safety timer always stops it.
- **New in v2:** an ultrasonic water-level sensor on the tank. It stops the pump before the tank runs dry and locks it until the tank is refilled.
- **If the sensor fails:** the pump also locks, so a broken sensor can't let it run dry either.

**[Go to the Garden Mister →](mister/)** (code, wiring pictures, tank set-up, printed box design, videos)

---

## Skills shown here
- **Mechanical design:** parametric CAD (Fusion 360), designing for 3D printing (tolerances, snap fits, print orientation), centrifugal blower and air-path design, hinge and latch design checked by sweeping the motion.
- **Embedded firmware (C++ on the ESP32 / ESP8266):** non-blocking state machines, PI wheel-speed control, interrupt encoders with noise filtering, I2C sensors, PWM / ESC / servo control, watchdog and fault handling, data in flash protected by a checksum.
- **Robotics:** odometry (gyro + encoders), a sonar map, coverage patterns, room recognition from WiFi fingerprints + floor markers, ultrasonic level sensing with filtering and hysteresis.
- **Electronics:** 3S Li-ion pack with BMS, buck regulation, motor drivers (TB6612, L298N), ESC, relays, level shifting, power budgeting, debugging with a multimeter.
- **Testing and documentation:**
  - firmware is checked on a PC against simulated sensors before it goes on the hardware;
  - every program has an `_explained.md` that walks through what each function does and why.

## Using the firmware
1. Install the Arduino IDE and the ESP32 or ESP8266 board package.
2. In the sketch folder, copy `secrets_example.h` to `secrets.h` and put your WiFi name and password in it. `secrets.h` is ignored by git, so your password never ends up on GitHub.
3. Open the `.ino`, choose the board and upload. Each project's README lists the libraries it needs.

Videos in this repository are silent clips. Click a moving preview to open the full video.

## License
MIT: see [LICENSE](LICENSE).
