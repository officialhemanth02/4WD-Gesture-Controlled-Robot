/*
 * 4WD Gesture-Controlled Robot — ESP32 ESP-NOW Receiver (Optional Variant)
 * ------------------------------------------------------------------------
 * Prints its STA MAC address on boot so you can paste it into tx_gesture_esp32_espnow.ino.
 */

#include <WiFi.h>
#include <esp_now.h>

const uint8_t PIN_ENA = 25, PIN_IN1 = 26, PIN_IN2 = 27;
const uint8_t PIN_ENB = 14, PIN_IN3 = 12, PIN_IN4 = 13;

const unsigned long FAILSAFE_MS = 500;
const unsigned long RAMP_MS     = 15;
const int MAX_STEP              = 18;

struct __attribute__((packed)) ControlPacket {
  int16_t leftSpeed;
  int16_t rightSpeed;
  uint8_t flags;
  uint8_t seq;
};

volatile int targetL = 0, targetR = 0;
volatile unsigned long lastRxMs = 0;
int curL = 0, curR = 0;
unsigned long lastRampMs = 0;

void setBank(uint8_t en, uint8_t a, uint8_t b, int spd) {
  int mag = constrain(abs(spd), 0, 255);
  if (mag < 12) {
    digitalWrite(a, LOW); digitalWrite(b, LOW); analogWrite(en, 0);
    return;
  }
  digitalWrite(a, spd > 0 ? HIGH : LOW);
  digitalWrite(b, spd < 0 ? HIGH : LOW);
  analogWrite(en, mag);
}

int ramp(int cur, int tgt) {
  int d = tgt - cur;
  if (d > MAX_STEP) return cur + MAX_STEP;
  if (d < -MAX_STEP) return cur - MAX_STEP;
  return tgt;
}

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  (void)info;
  if (len != (int)sizeof(ControlPacket)) return;
  ControlPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.flags & 0x01) {
    targetL = constrain((int)pkt.leftSpeed, -255, 255);
    targetR = constrain((int)pkt.rightSpeed, -255, 255);
    lastRxMs = millis();
  }
}

void setup() {
  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENB, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  setBank(PIN_ENA, PIN_IN1, PIN_IN2, 0);
  setBank(PIN_ENB, PIN_IN3, PIN_IN4, 0);

  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  Serial.print("Receiver MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    while (true) { delay(500); }
  }
  esp_now_register_recv_cb(onDataRecv);
}

void loop() {
  unsigned long now = millis();
  int tL = targetL, tR = targetR;
  if (now - lastRxMs > FAILSAFE_MS) { tL = 0; tR = 0; }

  if (now - lastRampMs >= RAMP_MS) {
    lastRampMs = now;
    curL = ramp(curL, tL);
    curR = ramp(curR, tR);
    setBank(PIN_ENA, PIN_IN1, PIN_IN2, curL);
    setBank(PIN_ENB, PIN_IN3, PIN_IN4, curR);
  }
}
