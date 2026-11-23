#include "arduinoMmi.h"

// Вариант sweep68: RX 8N1 (читаемый), TX/ACK временно 8E1 (правильный framing).
// Цель: проверить LED при корректном TX framing, сохраняя читаемый RX.

static constexpr uint8_t BTN_IDS[] = {
  0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,
  0x0A,0x0B,0x0C,0x0D,0x0E,0x0F,0x10,0x18,0x38
};
static constexpr uint8_t BTN_COUNT = sizeof(BTN_IDS) / sizeof(BTN_IDS[0]);
static const char* BTN_NAMES[] = {
  "BIG_WHEEL_PRESS","MEDIA","NAME","TEL","NAV","INFO","CAR","SETUP",
  "TOP_LEFT","BOTTOM_LEFT","PREV","TOP_RIGHT","BOTTOM_RIGHT","RETURN","NEXT","RADIO","SMALL_WHEEL_PRESS"
};

static bool rxLineOpen = false;
static uint32_t lastRxMs = 0;
static bool panelSeen = false;
static uint32_t panelFirstSeenMs = 0;
static uint32_t lastIllumMs = 0;
static bool sweepDone = false;
static bool sweepActive = false;
static uint8_t sweepIdx = 0;
static uint32_t sweepNextMs = 0;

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
  Serial3.end();
  Serial3.begin(9600, SERIAL_8E1);
  Serial3.write(frame, len + 5);
  Serial3.flush();
  Serial3.end();
  Serial3.begin(9600, SERIAL_8N1);
}

static void sendAck06() {
  Serial3.end();
  Serial3.begin(9600, SERIAL_8E1);
  Serial3.write((uint8_t)0x06);
  Serial3.flush();
  Serial3.end();
  Serial3.begin(9600, SERIAL_8N1);
  Serial.println(F("[TX -> PANEL ACK] 06 (auto-ACK burst, 8E1)"));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}
  Serial3.begin(9600, SERIAL_8N1);

  Serial.println();
  Serial.println(F("=== MMI sweep68 hack (RX 8N1 / TX 8E1) ==="));
  Serial.println(F("Port: Serial3 RX3=15 TX3=14"));
  Serial.println(F("No enableKeys. Auto ACK bursts in 8E1. Auto sweep68 after panel seen."));

  delay(300);
  endRxLine();
  Serial.println(F("[STAGE] Boot: illumination 60 FF"));
  sendStxFrame((const uint8_t[]){0x60, 0xFF}, 2);
  Serial.println(F("[STAGE] Waiting for panel..."));
}

void loop() {
  while (Serial3.available()) {
    uint8_t b = Serial3.read();
    if (!rxLineOpen) { Serial.print(F("[RX <- PANEL] ")); rxLineOpen = true; }
    printHex8(b); Serial.print(' ');
    lastRxMs = millis();
    if (!panelSeen) {
      panelSeen = true;
      panelFirstSeenMs = millis();
      endRxLine();
      Serial.println(F("[STAGE] Panel seen"));
    }
  }

  if (rxLineOpen && (millis() - lastRxMs) > 120) {
    endRxLine();
    sendAck06();
  }

  if (panelSeen && (millis() - lastIllumMs) > 650) {
    lastIllumMs = millis();
    sendStxFrame((const uint8_t[]){0x60, 0xFF}, 2);
  }

  if (panelSeen && !sweepDone && !sweepActive && (millis() - panelFirstSeenMs) > 5000) {
    sweepActive = true;
    sweepIdx = 0;
    sweepNextMs = millis();
    Serial.println(F("[STAGE] sweep68 start"));
  }
  if (sweepActive && (int32_t)(millis() - sweepNextMs) >= 0) {
    if (sweepIdx >= BTN_COUNT) {
      sweepActive = false;
      sweepDone = true;
      Serial.println(F("[STAGE] sweep68 done"));
    } else {
      uint8_t id = BTN_IDS[sweepIdx];
      endRxLine();
      Serial.print(F("[S68] setLight ON id=0x")); printHex8(id);
      Serial.print(' '); Serial.println(BTN_NAMES[sweepIdx]);
      if (id == 0x10) {
        uint8_t payload[4] = {0x68, 0x01, 0x10, 0x10};
        sendStxFrame(payload, 4);
      } else {
        uint8_t payload[3] = {0x68, 0x01, id};
        sendStxFrame(payload, 3);
      }
      sweepIdx++;
      sweepNextMs = millis() + 800;
    }
  }
}
