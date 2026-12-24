# Mapper v1: the test robot that came before Chitti

A small, cheap robot built in October 2026 to learn the basics before designing the real vacuum: move correctly, know where it is, and see what's around it. No suction yet.

![Mapper wiring, every wire](images/mapper_wiring_all_wires.png)

## Hardware
- ESP32, L298N motor driver, 2 × BO 95 rpm motors with 65 mm wheels, ball caster, 4×AA for the motors, a power bank for the ESP32
- 2 × LM393 slot encoders with 3D-printed 20-slot discs
- HC-SR04 sonar on an SG90 servo: a stop-and-scan "radar"
- KW11 micro-switch bumpers
- MPU6050 gyro (added on day 4)

## Firmware: [`firmware/mapper_drive_scan`](firmware/mapper_drive_scan/)
- **Phone drive pad:** hold an arrow to drive, release to stop. The robot also stops by itself if the phone goes quiet for 400 ms, for example when WiFi drops.
- **Safety:** the sonar checks ahead 10× a second while driving forward and stops under 15 cm. Bumpers stop the robot and back it off; forward stays locked until the arrow is released.
- **Radar scan:** sweeps 0–180° in 10° steps, takes the median of 3 pings per angle and draws the result on the phone.
- **Encoders:** interrupt counting with a spark-noise filter (a real tick must still be HIGH and come at least 8 ms after the last one).

Library: **ESP32Servo** (Kevin Harrington). Copy `secrets_example.h` to `secrets.h` first.

## What it taught us, and how Chitti changed because of it
- BO motors + L298N are too crude for straight lines → Chitti uses N20 encoder motors, TB6612 drivers and per-wheel PI speed control.
- Encoder pulses pick up motor noise → filtered in software from day one.
- A sonar beam is wide, so the radar picture is blurry → the turret sweep is narrowed to ±40° in front.
- Wheel encoders and the gyro drift over a whole house → markers on the floor plus WiFi fingerprints to know which room it's in.
