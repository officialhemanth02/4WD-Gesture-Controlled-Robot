/*
 * 4WD Gesture-Controlled Robot — Rover Receiver (Arduino Uno/Nano + NRF24L01 + L298N)
 * -----------------------------------------------------------------------------------
 * - Receives proportional left/right differential speed commands over NRF24L01
 * - Failsafe watchdog stops all 4 motors if no valid packet arrives for > 500 ms
 * - Smooth PWM ramping prevents current spikes and tire slip during sudden reversals
 * - Clear Serial debug output at 115200 baud
 *
 * Library required: RF24 (by TMRh20)
 */

#include <SPI.h>
#include <RF24.h>

// ===================== PIN CONFIGURATION =====================
// Left Motor Bank (Front-Left + Rear-Left in parallel)
const uint8_t PIN_ENA = 5;   // PWM
const uint8_t PIN_IN1 = 7;
const uint8_t PIN_IN2 = 8;

// Right Motor Bank (Front-Right + Rear-Right in parallel)
const uint8_t PIN_ENB = 6;   // PWM
const uint8_t PIN_IN3 = 4;
const uint8_t PIN_IN4 = 3;

// NRF24L01 & Status LED
const uint8_t PIN_CE  = 9;
const uint8_t PIN_CSN = 10;
const uint8_t PIN_LED = 2;

const uint8_t RF_CHANNEL = 108;
const uint64_t PIPE_ADDR = 0xE8E8F0F0E1LL;

// ===================== SAFETY & RAMPING =====================
const unsigned long FAILSAFE_TIMEOUT_MS = 500;
const unsigned long RAMP_INTERVAL_MS    = 15;
const int MAX_PWM_STEP                  = 18; // Max PWM delta per 15 ms tick (~210 ms 0->255)
const unsigned long DBG_INTERVAL_MS     = 250;

struct __attribute__((packed)) ControlPacket {
  int16_t leftSpeed;   // -255 to +255
  int16_t rightSpeed;  // -255 to +255
  uint8_t flags;
  uint8_t seq;
};

RF24 radio(PIN_CE, PIN_CSN);

int targetLeft   = 0;
int targetRight  = 0;
int currentLeft  = 0;
int currentRight = 0;

unsigned long lastPacketMs = 0;
unsigned long lastRampMs   = 0;
unsigned long lastDbgMs    = 0;
unsigned long lastLedMs    = 0;
bool ledState              = false;
bool failsafeActive        = true;
uint8_t lastSeq            = 0;

// ===================== MOTOR HELPERS =====================
void setBank(uint8_t enPin, uint8_t inA, uint8_t inB, int speedSigned) {
  int mag = abs(speedSigned);
  if (mag > 255) mag = 255;

  if (mag < 12) { // Low PWM cut prevents motor whine at near-zero
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    analogWrite(enPin, 0);
    return;
  }

  if (speedSigned > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  }
  analogWrite(enPin, mag);
}

int rampToward(int currentVal, int targetVal, int maxStep) {
  int diff = targetVal - currentVal;
  if (diff > maxStep) return currentVal + maxStep;
  if (diff < -maxStep) return currentVal - maxStep;
  return targetVal;
}

// ===================== SETUP & LOOP =====================
void setup() {
  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENB, OUTPUT); pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

  setBank(PIN_ENA, PIN_IN1, PIN_IN2, 0);
  setBank(PIN_ENB, PIN_IN3, PIN_IN4, 0);

  Serial.begin(115200);
  if (!radio.begin()) {
    Serial.println(F("ERROR: NRF24L01 init failed. Check wiring & 3.3V power."));
    while (true) { delay(500); }
  }
  radio.setChannel(RF_CHANNEL);
  radio.setPALevel(RF24_PA_LOW);
  radio.setDataRate(RF24_250KBPS);
  radio.setPayloadSize(sizeof(ControlPacket));
  radio.openReadingPipe(1, PIPE_ADDR);
  radio.startListening();

  Serial.println(F("RX Ready. Waiting for transmitter (failsafe armed at 500 ms)."));
}

void loop() {
  unsigned long now = millis();

  // Drain any queued packets and keep the freshest command
  while (radio.available()) {
    ControlPacket pkt;
    radio.read(&pkt, sizeof(pkt));
    if (pkt.flags & 0x01) {
      targetLeft   = constrain((int)pkt.leftSpeed, -255, 255);
      targetRight  = constrain((int)pkt.rightSpeed, -255, 255);
      lastSeq      = pkt.seq;
      lastPacketMs = now;
      failsafeActive = false;
    }
  }

  // Failsafe watchdog
  if (now - lastPacketMs > FAILSAFE_TIMEOUT_MS) {
    failsafeActive = true;
    targetLeft  = 0;
    targetRight = 0;
  }

  // Smooth PWM ramping
  if (now - lastRampMs >= RAMP_INTERVAL_MS) {
    lastRampMs = now;
    currentLeft  = rampToward(currentLeft, targetLeft, MAX_PWM_STEP);
    currentRight = rampToward(currentRight, targetRight, MAX_PWM_STEP);
    setBank(PIN_ENA, PIN_IN1, PIN_IN2, currentLeft);
    setBank(PIN_ENB, PIN_IN3, PIN_IN4, currentRight);
  }

  // Status LED: solid ON when link healthy, blinking in failsafe
  if (!failsafeActive) {
    digitalWrite(PIN_LED, HIGH);
  } else if (now - lastLedMs >= 250) {
    lastLedMs = now;
    ledState = !ledState;
    digitalWrite(PIN_LED, ledState);
  }

  // Serial debug
  if (now - lastDbgMs >= DBG_INTERVAL_MS) {
    lastDbgMs = now;
    Serial.print(failsafeActive ? F("[FAILSAFE] ") : F("[LINK_OK]  "));
    Serial.print(F("seq=")); Serial.print(lastSeq);
    Serial.print(F(" target=(")); Serial.print(targetLeft); Serial.print(','); Serial.print(targetRight);
    Serial.print(F(") out=(")); Serial.print(currentLeft); Serial.print(','); Serial.print(currentRight);
    Serial.print(F(") age_ms=")); Serial.println(now - lastPacketMs);
  }
}
