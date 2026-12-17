/*
 * 4WD Gesture-Controlled Robot — Wearable Transmitter (Arduino Nano + MPU6050 + NRF24L01)
 * --------------------------------------------------------------------------------------
 * - Calibrates MPU6050 gyroscope offsets on boot (keep hand flat & still ~2 s)
 * - Uses a complementary filter (96% gyro / 4% accel) to reduce hand jitter
 * - Applies neutral deadzone and maps pitch/roll to proportional differential speeds
 * - Sends compact 6-byte ControlPacket at 25 Hz over NRF24L01
 *
 * Library required: RF24 (by TMRh20)
 */

#include <SPI.h>
#include <Wire.h>
#include <RF24.h>

// ===================== PIN & RADIO CONFIG =====================
const uint8_t PIN_CE  = 9;
const uint8_t PIN_CSN = 10;
const uint8_t RF_CHANNEL = 108; // High channel avoids most 2.4 GHz Wi-Fi traffic
const uint64_t PIPE_ADDR = 0xE8E8F0F0E1LL;

const uint8_t MPU_ADDR = 0x68;

// ===================== TUNABLE PARAMETERS =====================
const float COMP_ALPHA       = 0.96f;  // Gyro weight in complementary filter
const float DEADZONE_DEG     = 8.0f;   // Ignore tiny hand wobble around neutral
const float MAX_TILT_DEG     = 38.0f;  // Tilt angle corresponding to full PWM (255)
const unsigned long TX_INTERVAL_MS = 40; // 25 Hz packet rate
const unsigned long DBG_INTERVAL_MS = 200;

struct __attribute__((packed)) ControlPacket {
  int16_t leftSpeed;   // -255 to +255
  int16_t rightSpeed;  // -255 to +255
  uint8_t flags;       // Bit 0: active (1)
  uint8_t seq;         // Rolling sequence number
};

RF24 radio(PIN_CE, PIN_CSN);

float gyroXOffset = 0.0f;
float gyroYOffset = 0.0f;
float anglePitch  = 0.0f;
float angleRoll   = 0.0f;

unsigned long lastImuUs   = 0;
unsigned long lastTxMs    = 0;
unsigned long lastDbgMs   = 0;
uint8_t packetSeq         = 0;

// ===================== MPU6050 LOW-LEVEL I2C =====================
void writeMpuReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

bool readMpuRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t got = Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t)true);
  if (got < 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip temperature bytes
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip gz
  return true;
}

void calibrateGyro(uint16_t samples = 400) {
  Serial.println(F("Calibrating MPU6050... hold hand flat and still."));
  long sumGx = 0, sumGy = 0;
  uint16_t valid = 0;
  for (uint16_t i = 0; i < samples; i++) {
    int16_t ax, ay, az, gx, gy;
    if (readMpuRaw(ax, ay, az, gx, gy)) {
      sumGx += gx;
      sumGy += gy;
      valid++;
    }
    delay(4);
  }
  if (valid > 0) {
    gyroXOffset = (float)sumGx / valid;
    gyroYOffset = (float)sumGy / valid;
  }
  Serial.print(F("Done. gyroXOffset=")); Serial.print(gyroXOffset);
  Serial.print(F(" gyroYOffset=")); Serial.println(gyroYOffset);
}

float applyDeadzone(float angleDeg) {
  if (fabs(angleDeg) < DEADZONE_DEG) return 0.0f;
  float sign = (angleDeg >= 0.0f) ? 1.0f : -1.0f;
  float scaled = (fabs(angleDeg) - DEADZONE_DEG) / (MAX_TILT_DEG - DEADZONE_DEG);
  return sign * constrain(scaled, 0.0f, 1.0f);
}

// ===================== SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Wake MPU6050, set +/-2g accel and +/-250 deg/s gyro, enable DLPF (~44 Hz)
  writeMpuReg(0x6B, 0x00);
  writeMpuReg(0x1A, 0x03);
  writeMpuReg(0x1B, 0x00);
  writeMpuReg(0x1C, 0x00);
  delay(100);

  calibrateGyro(400);

  if (!radio.begin()) {
    Serial.println(F("ERROR: NRF24L01 init failed. Check wiring & 3.3V power."));
    while (true) { delay(500); }
  }
  radio.setChannel(RF_CHANNEL);
  radio.setPALevel(RF24_PA_LOW);     // Use RF24_PA_MAX only with solid external 3.3V supply
  radio.setDataRate(RF24_250KBPS);   // Better range & link stability than 2 Mbps
  radio.setPayloadSize(sizeof(ControlPacket));
  radio.openWritingPipe(PIPE_ADDR);
  radio.stopListening();

  lastImuUs = micros();
  Serial.println(F("TX Ready."));
}

void loop() {
  unsigned long nowUs = micros();
  float dt = (nowUs - lastImuUs) * 1e-6f;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.01f;
  lastImuUs = nowUs;

  int16_t ax, ay, az, gx, gy;
  if (readMpuRaw(ax, ay, az, gx, gy)) {
    // Accelerometer tilt angles (degrees)
    float accelPitch = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 57.2958f;
    float accelRoll  = atan2((float)ay, sqrt((float)ax * ax + (float)az * az)) * 57.2958f;

    // Gyroscope rates (deg/s for +/-250 dps scale -> 131 LSB/(deg/s))
    float gyroRatePitch = -((float)gy - gyroYOffset) / 131.0f;
    float gyroRateRoll  =  ((float)gx - gyroXOffset) / 131.0f;

    // Complementary filter
    anglePitch = COMP_ALPHA * (anglePitch + gyroRatePitch * dt) + (1.0f - COMP_ALPHA) * accelPitch;
    angleRoll  = COMP_ALPHA * (angleRoll  + gyroRateRoll  * dt) + (1.0f - COMP_ALPHA) * accelRoll;
  }

  unsigned long nowMs = millis();
  if (nowMs - lastTxMs >= TX_INTERVAL_MS) {
    lastTxMs = nowMs;

    float throttle = applyDeadzone(anglePitch); // -1.0 to +1.0
    float turn     = applyDeadzone(angleRoll);  // -1.0 to +1.0

    // Differential mix for 4WD skid steering
    float leftNorm  = throttle + turn;
    float rightNorm = throttle - turn;

    float maxMag = max(fabs(leftNorm), fabs(rightNorm));
    if (maxMag > 1.0f) {
      leftNorm  /= maxMag;
      rightNorm /= maxMag;
    }

    ControlPacket pkt;
    pkt.leftSpeed  = (int16_t)round(leftNorm * 255.0f);
    pkt.rightSpeed = (int16_t)round(rightNorm * 255.0f);
    pkt.flags      = 0x01;
    pkt.seq        = packetSeq++;

    bool ok = radio.write(&pkt, sizeof(pkt));

    if (nowMs - lastDbgMs >= DBG_INTERVAL_MS) {
      lastDbgMs = nowMs;
      Serial.print(F("P=")); Serial.print(anglePitch, 1);
      Serial.print(F(" R=")); Serial.print(angleRoll, 1);
      Serial.print(F(" | L=")); Serial.print(pkt.leftSpeed);
      Serial.print(F(" R=")); Serial.print(pkt.rightSpeed);
      Serial.print(F(" seq=")); Serial.print(pkt.seq);
      Serial.println(ok ? F(" [OK]") : F(" [NO_ACK]"));
    }
  }
}
