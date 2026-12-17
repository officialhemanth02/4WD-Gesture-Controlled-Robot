/*
 * 4WD Gesture-Controlled Robot — ESP32 ESP-NOW Transmitter (Optional Variant)
 * ---------------------------------------------------------------------------
 * Eliminates external NRF24L01 radios by using ESP32's built-in 2.4 GHz ESP-NOW.
 * Replace RECEIVER_MAC below with the MAC address printed by rx_rover_esp32_espnow.
 */

#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>

// Replace with your receiver ESP32 STA MAC address
uint8_t RECEIVER_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

const uint8_t MPU_ADDR   = 0x68;
const float COMP_ALPHA   = 0.96f;
const float DEADZONE_DEG = 8.0f;
const float MAX_TILT_DEG = 38.0f;

struct __attribute__((packed)) ControlPacket {
  int16_t leftSpeed;
  int16_t rightSpeed;
  uint8_t flags;
  uint8_t seq;
};

float gyroXOffset = 0.0f, gyroYOffset = 0.0f;
float anglePitch = 0.0f, angleRoll = 0.0f;
unsigned long lastImuUs = 0, lastTxMs = 0;
uint8_t seq = 0;

void writeMpu(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(val);
  Wire.endTransmission(true);
}

bool readMpu(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14, (uint8_t)true) < 14) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  return true;
}

float applyDeadzone(float deg) {
  if (fabs(deg) < DEADZONE_DEG) return 0.0f;
  float s = (deg >= 0.0f) ? 1.0f : -1.0f;
  return s * constrain((fabs(deg) - DEADZONE_DEG) / (MAX_TILT_DEG - DEADZONE_DEG), 0.0f, 1.0f);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  writeMpu(0x6B, 0x00); writeMpu(0x1A, 0x03);
  delay(100);

  long sx = 0, sy = 0; int n = 0;
  for (int i = 0; i < 300; i++) {
    int16_t ax, ay, az, gx, gy;
    if (readMpu(ax, ay, az, gx, gy)) { sx += gx; sy += gy; n++; }
    delay(4);
  }
  if (n > 0) { gyroXOffset = (float)sx / n; gyroYOffset = (float)sy / n; }

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) { delay(500); }
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, RECEIVER_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  lastImuUs = micros();
  Serial.println("ESP-NOW TX Ready");
}

void loop() {
  unsigned long nowUs = micros();
  float dt = (nowUs - lastImuUs) * 1e-6f;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.01f;
  lastImuUs = nowUs;

  int16_t ax, ay, az, gx, gy;
  if (readMpu(ax, ay, az, gx, gy)) {
    float aP = atan2((float)ax, sqrt((float)ay * ay + (float)az * az)) * 57.2958f;
    float aR = atan2((float)ay, sqrt((float)ax * ax + (float)az * az)) * 57.2958f;
    anglePitch = COMP_ALPHA * (anglePitch - ((gy - gyroYOffset) / 131.0f) * dt) + (1.0f - COMP_ALPHA) * aP;
    angleRoll  = COMP_ALPHA * (angleRoll  + ((gx - gyroXOffset) / 131.0f) * dt) + (1.0f - COMP_ALPHA) * aR;
  }

  if (millis() - lastTxMs >= 40) {
    lastTxMs = millis();
    float t = applyDeadzone(anglePitch), r = applyDeadzone(angleRoll);
    float l = t + r, ri = t - r;
    float m = max(fabs(l), fabs(ri));
    if (m > 1.0f) { l /= m; ri /= m; }

    ControlPacket pkt = { (int16_t)(l * 255), (int16_t)(ri * 255), 0x01, seq++ };
    esp_now_send(RECEIVER_MAC, (uint8_t*)&pkt, sizeof(pkt));
  }
}
