<<<<<<< HEAD
# 4WD Wireless Gesture-Controlled Robot

A two-node wireless 4-wheel-drive (4WD) robot controlled by hand tilt using an **MPU6050 IMU** and **NRF24L01** 2.4 GHz radio (plus an optional **ESP32 + ESP-NOW** variant). Built with complementary filtering, proportional differential steering, smooth PWM ramping, and a 500 ms signal-loss failsafe watchdog.

## Highlights

- **Startup IMU calibration & complementary filter:** Samples resting gyro bias on boot and fuses accelerometer + gyroscope readings to cut down hand jitter and drift.
- **Proportional differential steering:** Maps hand pitch (forward/reverse) and roll (left/right) into smooth left/right motor bank speeds (`-255` to `+255`) with a configurable neutral deadzone.
- **500 ms failsafe watchdog:** If wireless packets stop arriving for more than 500 ms (out of range or transmitter powered off), the receiver automatically stops all four motors.
- **Smooth PWM ramping:** Limits how fast motor PWM can change per loop tick so sudden hand reversals don't slam the H-bridge with current spikes or slip the tires.
- **Two radio options included:** Arduino Nano/Uno + NRF24L01 (`tx_gesture_nano_nrf24` / `rx_rover_uno_nrf24`) and ESP32 + ESP-NOW (`esp32_espnow_variant`).

## Bill of Materials (BOM)

### Node 1 — Wearable Hand Transmitter
| Component | Qty | Notes |
| --- | --- | --- |
| Microcontroller | 1 | Arduino Nano (ATmega328P) — or ESP32 DevKit v1 |
| IMU Sensor | 1 | MPU6050 6-axis accelerometer + gyroscope (I²C) |
| Radio Module | 1 | NRF24L01 (2.4 GHz SPI) — skip if using ESP32 ESP-NOW |
| 3.3V Regulator / Adapter | 1 | NRF24L01 breakout adapter board (AMS1117-3.3) + 10 µF decoupling cap |
| Power Source | 1 | 9V battery (into VIN) or 5V USB power bank / LiPo + boost |
| Wearable Mount | 1 | Lightweight glove or wrist/palm strap |

### Node 2 — 4WD Rover Receiver
| Component | Qty | Notes |
| --- | --- | --- |
| Microcontroller | 1 | Arduino Uno or Nano — or ESP32 DevKit v1 |
| Chassis & Motors | 1 kit | 4WD chassis with 4× TT DC gear motors (3–6V, ~200 RPM) |
| Motor Driver | 1 (or 2) | **Option A:** L298N Dual H-Bridge — **Option B:** 2× TB6612FNG (cooler, less voltage drop) |
| Radio Module | 1 | NRF24L01 + 3.3V adapter board (with 10 µF cap across VCC/GND) |
| Motor Battery Pack | 1 | 2S Li-ion (7.4V, 2000 mAh+ high-discharge 18650) or 6× AA NiMH (7.2V) |
| Logic Battery Pack | 1 | Separate 9V DC / 5V USB pack (prevents brownouts on Uno + radio) |

## Power & Current Budget

| Subsystem | Voltage | Typical Current | Peak / Stall Current | Power Note |
| --- | --- | --- | --- | --- |
| 4× TT DC Gear Motors (2/bank) | 6V nominal | 0.8–1.2 A | 2.4–3.2 A | Skid turns draw high lateral load |
| L298N Drop | -1.8V to -2.2V | — | — | Needs ~8.0–8.4V full 2S pack for ~6V at motors |
| Dual TB6612FNG Alternative | ~0.3V drop | — | — | Recommended for longer runtime & cooler thermals |
| NRF24L01 Radio | **3.3V ONLY** | 12–15 mA | ~115 mA (PA+LNA TX) | **Never connect VCC to 5V**; Arduino 3.3V pin can brown out during TX bursts |
| MPU6050 IMU | 3.3V–5V (GY-521 board) | ~4 mA | ~5 mA | Onboard LDO on GY-521 accepts 5V safely |
| Arduino Nano/Uno | 5V | ~40–50 mA | ~80 mA | Always tie GND of motor pack and logic rail together |

## Pinout & Wiring Tables

### Transmitter — Arduino Nano + MPU6050 + NRF24L01
| Nano Pin | Connected Pin | Function |
| --- | --- | --- |
| A4 (SDA) | MPU6050 `SDA` | I²C data |
| A5 (SCL) | MPU6050 `SCL` | I²C clock |
| D9 | NRF24L01 `CE` | Chip Enable |
| D10 | NRF24L01 `CSN` | SPI Chip Select |
| D11 | NRF24L01 `MOSI` | SPI MOSI |
| D12 | NRF24L01 `MISO` | SPI MISO |
| D13 | NRF24L01 `SCK` | SPI Clock |
| 5V | MPU6050 `VCC` & NRF24 adapter `VIN` | Regulated 5V (adapter outputs clean 3.3V) |
| GND | Common GND | Shared ground |

### Receiver — Arduino Uno/Nano + NRF24L01 + L298N
| Uno/Nano Pin | Connected Pin | Function |
| --- | --- | --- |
| D5 (PWM) | L298N `ENA` | Left motor bank speed |
| D7 | L298N `IN1` | Left bank direction A |
| D8 | L298N `IN2` | Left bank direction B |
| D6 (PWM) | L298N `ENB` | Right motor bank speed |
| D4 | L298N `IN3` | Right bank direction A |
| D3 | L298N `IN4` | Right bank direction B |
| D9 | NRF24L01 `CE` | Chip Enable |
| D10 | NRF24L01 `CSN` | SPI Chip Select |
| D11 | NRF24L01 `MOSI` | SPI MOSI |
| D12 | NRF24L01 `MISO` | SPI MISO |
| D13 | NRF24L01 `SCK` | SPI Clock |
| D2 | Optional Status LED | Solid ON = link active, blinking = failsafe |
| GND | Common GND bus | Shared across Uno, L298N, NRF24 adapter |

> **Why D3/D4 instead of D9/D11?** Pins D9–D13 are used by SPI + NRF24L01 `CE`/`CSN`, so the right motor bank direction pins stay clear of the radio bus.

## Radio Packet Format

Both nodes exchange a compact 6-byte struct at ~25 Hz (every 40 ms):

```cpp
struct ControlPacket {
  int16_t leftSpeed;   // -255 to +255
  int16_t rightSpeed;  // -255 to +255
  uint8_t flags;       // Bit 0: active (1) / armed
  uint8_t seq;         // Rolling packet counter (0-255)
};
```

## Calibration Guide

1. **Mount the MPU6050 flat** on the back of your glove or palm board with the X-axis pointing toward your fingers and Y-axis toward the side.
2. **Hold your hand flat and still for ~2 seconds after power-up.** The transmitter prints `Calibrating MPU6050...` and measures 400 resting samples to zero out gyro bias.
3. **Check Serial Monitor (`115200` baud)** while tilting:
   - Tilt forward → `leftSpeed` and `rightSpeed` should both go positive (`+100` to `+255`).
   - Tilt backward → both should go negative.
   - Tilt left → `leftSpeed` drops/reverses while `rightSpeed` increases.
   - Tilt right → `rightSpeed` drops/reverses while `leftSpeed` increases.
4. **Tune feel:** Adjust `DEADZONE_DEG` (default `8.0°`) if the rover creeps at neutral, and `MAX_TILT_DEG` (default `38.0°`) to make full-speed steering sharper or gentler.

## Motor-Bank Polarity Check

Lift all 4 wheels off the table before testing wireless steering:
1. Tilt forward slowly and confirm **both left wheels** and **both right wheels** spin forward.
2. If one single wheel spins backward, swap its two wires at the motor driver terminal.
3. If an entire side spins backward, swap the two bank wires or swap `IN1/IN2` (left) or `IN3/IN4` (right).
4. Once verified, put the rover on the floor and test turning off the transmitter while moving—all 4 motors should stop within **0.5 seconds** (failsafe check).

## Wireless Troubleshooting Checklist

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| `RF24 init failed` on Serial | Loose SPI wire or dead 3.3V supply | Recheck `MOSI`/`MISO`/`SCK`/`CSN`/`CE`; use a dedicated 3.3V regulator with a 10 µF capacitor |
| Packets drop randomly when motors run | RF noise / 3.3V dip | Move NRF24L01 away from DC motors; add 0.1 µF ceramic caps across motor terminals |
| Rover moves even with flat hand | Gyro drift or tilted glove mount | Keep hand still during startup calibration; raise `DEADZONE_DEG` from `8` to `12` |
| Controls feel inverted (left turns right) | MPU6050 rotated 90°/180° | Flip sign of `pitch` or `roll` in transmitter mapping |
| Rover stops briefly every second | Marginal power level / interference | Change RF channel (`RF_CHANNEL`) away from crowded Wi-Fi channels (try `108` or `115`) |

## Required Libraries

- **Arduino Nano/Uno NRF24L01 version:** `RF24` (by TMRh20) + built-in `Wire` and `SPI`
- **ESP32 ESP-NOW version:** Built-in `WiFi` and `esp_now` (replace receiver MAC address in `tx_gesture_esp32_espnow.ino`)

## License

MIT License — see `LICENSE`.
=======
# 4WD-Gesture-Controlled-Robot
A hands-on robotics project where I built a 4WD robot car that can be controlled using hand gestures. It uses an Arduino Nano and NRF24L01 wireless modules to receive and transmit control signals. This project helped me explore embedded programming, wireless communication, Arduino and practical robotics.

## 🎥 Project Demonstration

[Watch my 4WD Gesture-Controlled Robot in action](https://youtube.com/shorts/ywaSR4d-ZbA)
>>>>>>> 47d31f3e18abdbc086554f0d70febfd9093a26a8
