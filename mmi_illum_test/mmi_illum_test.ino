#include "arduinoMmi.h"

// Тест: 60 xx (illum) + 64 xx 01 (highlight) + NAV ON (68 01 05).
// ВНИМАНИЕ: 64 99 01 на этой панели ранее вешал панель - НЕ используем 99.
// Чистый 8E1, без enableKeys, авто-ACK burst.

static const uint8_t ILLUM_VALUES[] = {0xFF, 0x7F, 0x10, 0x01};
static const uint8_t HIGHLIGHT_VALUES[] = {0x01, 0x7F, 0xFF, 0x10};
static constexpr uint8_t STEP_COUNT = sizeof(ILLUM_VALUES) / sizeof(ILLUM_VALUES[0]);

static bool rxLineOpen = false;
static uint32_t lastRxMs = 0;
static bool panelSeen = false;
static uint32_t lastIllumMs = 0;
static uint32_t lastNavMs = 0;
static uint32_t lastStepMs = 0;
static uint8_t stepIdx = 0;

static void endRxLine() { if (rxLineOpen) { Serial.println(); rxLineOpen = false; } }
static void printHex8(uint8_t b) { if (b < 0x10) Serial.print('0'); Serial.print(b, HEX); }

static void sendStxFrame(const uint8_t *payload, uint8_t len) {
  uint8_t frame[13];
  frame[0] = 0x10; frame[1] = 0x02;
  uint8_t cs = 0x25;
  for (uint8_t i = 0; i < len; i++) { frame[2 + i] = payload[i]; cs += payload[i]; }
  frame[2 + len] = 0x10; frame[3 + len] = 0x03; frame[4 + len] = cs;
  endRxLine();
  Serial.print(F("[TX -> PANEL] "));
  for (uint8_t i = 0; i < len + 5; i++) { printHex8(frame[i]); Serial.print(' '); }
  Serial.println();
  Serial3.write(frame, len + 5);
  Serial3.flush();
}

static void sendIllum() {
  uint8_t v = ILLUM_VALUES[stepIdx];
  uint8_t payload[2] = {0x60, v};
  endRxLine();
  Serial.print(F("[STAGE] illum 60 ")); printHex8(v); Serial.println();
  sendStxFrame(payload, 2);
}

static void sendHighlight() {
  uint8_t v = HIGHLIGHT_VALUES[stepIdx];
  uint8_t payload[3] = {0x64, v, 0x01};
  endRxLine();
  Serial.print(F("[STAGE] highlight 64 ")); printHex8(v); Serial.println(F(" 01"));
  sendStxFrame(payload, 3);
}

static void sendNavOn() {
  uint8_t payload[3] = {0x68, 0x01, 0x05};
  endRxLine();
  Serial.println(F("[STAGE] NAV ON 68 01 05"));
  sendStxFrame(payload, 3);
}

static void sendCurrentStep() {
  sendIllum();
  sendHighlight();
  sendNavOn();
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}
  Serial3.begin(9600, SERIAL_8E1);

  Serial.println();
  Serial.println(F("=== MMI illum+highlight+LED test ==="));
  Serial.println(F("Port: Serial3 RX3=15 TX3=14, 9600 8E1"));
  Serial.println(F("Cycles 60 xx and 64 xx 01 (skips 99). Sends NAV ON."));

  delay(300);
  sendCurrentStep();
}

void loop() {
  while (Serial3.available()) {
    uint8_t b = Serial3.read();
    if (!rxLineOpen) { Serial.print(F("[RX <- PANEL] ")); rxLineOpen = true; }
    printHex8(b); Serial.print(' ');
    lastRxMs = millis();
    if (!panelSeen) {
      panelSeen = true;
      endRxLine();
      Serial.println(F("[STAGE] Panel seen"));
    }
  }

  if (rxLineOpen && (millis() - lastRxMs) > 120) {
    endRxLine();
    Serial3.write((uint8_t)0x06);
    Serial3.flush();
    Serial.println(F("[TX -> PANEL ACK] 06 (auto-ACK burst)"));
  }

  uint32_t now = millis();
  if (panelSeen && (now - lastIllumMs) > 650) {
    lastIllumMs = now;
    sendIllum();
  }
  if (panelSeen && (now - lastNavMs) > 1000) {
    lastNavMs = now;
    sendHighlight();
    sendNavOn();
  }
  if (panelSeen && (now - lastStepMs) > 5000) {
    lastStepMs = now;
    stepIdx = (stepIdx + 1) % STEP_COUNT;
    endRxLine();
    Serial.print(F("[STAGE] Next step illum=60 ")); printHex8(ILLUM_VALUES[stepIdx]);
    Serial.print(F(" highlight=64 ")); printHex8(HIGHLIGHT_VALUES[stepIdx]); Serial.println(F(" 01"));
    sendCurrentStep();
  }
}
