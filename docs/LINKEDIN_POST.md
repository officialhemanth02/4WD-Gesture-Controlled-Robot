# GitHub & LinkedIn Copy — Project 2: 4WD Gesture-Controlled Robot (Human-Written)

## GitHub "About" Description
```text
Wireless 4WD gesture-controlled robot using an MPU6050 IMU and NRF24L01 radio (plus an ESP32 ESP-NOW option). Features complementary tilt filtering, proportional skid steering, smooth PWM ramping, and a 500 ms failsafe stop.
```
Suggested topics: `arduino` `esp32` `mpu6050` `nrf24l01` `esp-now` `robotics` `embedded-systems` `gesture-control` `4wd-robot` `cpp`

## LinkedIn Post
```text
Built the second project in my robotics series: a wireless 4WD gesture-controlled robot using a hand-mounted MPU6050 IMU.

Instead of simple forward/back on/off thresholds, I wanted it to feel responsive and safe to drive. On the transmitter side (Arduino Nano + NRF24L01, plus an ESP32 ESP-NOW version), it calibrates gyro drift on startup, runs a complementary filter to cut down hand jitter, and mixes pitch and roll into proportional left/right speeds for skid steering.

On the rover side, I added smooth PWM ramping so quick hand reversals don't spike the driver or slip the tires, and a 500 ms watchdog that stops all four motors automatically if the radio link drops.

Demo video: [Link]
Code, pinout tables, calibration notes & troubleshooting guide: [Link]

Next up is Project 3: a multi-DOF Arduino robotic arm with record-and-playback motion and Serial control.

#Arduino #Robotics #EmbeddedSystems #ESP32 #IoT
```

## LinkedIn "Projects" Section
```text
Built a two-node wireless 4WD gesture-controlled robot in C++ using Arduino Nano/Uno with NRF24L01 (and an optional ESP32 ESP-NOW variant). Implemented startup MPU6050 calibration, a complementary filter with deadzone control, and proportional differential steering over a 25 Hz packed radio protocol. Added smooth PWM ramping and a 500 ms signal-loss failsafe watchdog on the receiver to protect the motor driver and prevent runaway behavior.
```
