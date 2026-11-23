#include "arduinoMmi.h"

// MMI 3G / E380 panel diag via vendored arduinoMMI.
// Mega 2560: Serial3 RX3=15 <- panel TX, TX3=14 -> panel RX, common GND.
// Working MMI_3G reference used hardware RX inverter + SERIAL_8E1.

static constexpr uint8_t MMI_BUTTON_COUNT = 17;
static constexpr uint8_t MMI_WHEEL_COUNT = 2;
static constexpr uint8_t MMI_BUFFER_SIZE = 32;
static uint8_t gIllumination = 0xFF;

struct ButtonMapEntry {
  uint8_t id;
  const char *name;
};

static const ButtonMapEntry kButtons[] = {
  {0x01, "BIG_WHEEL_PRESS"},
  {0x02, "MEDIA"},
  {0x03, "NAME"},
  {0x04, "TEL"},
  {0x05, "NAV"},
  {0x06, "INFO"},
  {0x07, "CAR"},
  {0x08, "SETUP"},
  {0x0A, "TOP_LEFT"},
  {0x0B, "BOTTOM_LEFT"},
  {0x0C, "PREV"},
  {0x0D, "TOP_RIGHT"},
  {0x0E, "BOTTOM_RIGHT"},
  {0x0F, "RETURN"},
  {0x10, "NEXT"},
  {0x18, "RADIO"},
  {0x38, "SMALL_WHEEL_PRESS"},
};
static constexpr size_t kButtonEntryCount = sizeof(kButtons) / sizeof(kButtons[0]);

struct WheelMapEntry {
  uint8_t id;
  const char *name;
};

static const WheelMapEntry kWheels[] = {
  {0x50, "BIG_WHEEL"},
  {0x40, "SMALL_WHEEL"},
};
static constexpr size_t kWheelEntryCount = sizeof(kWheels) / sizeof(kWheels[0]);

Mmi mmi(&Serial3, SERIAL_8E1, MMI_BUFFER_SIZE, MMI_BUTTON_COUNT, MMI_WHEEL_COUNT);
MmiButton *gButtons[kButtonEntryCount] = {nullptr};
MmiLight  *gLights[kButtonEntryCount]  = {nullptr};
MmiWheel  *gWheels[kWheelEntryCount]  = {nullptr};
bool gLastPressed[kButtonEntryCount] = {false};

static bool gVerbose = false;

// --- RAW sniff / burst ---
static uint8_t sniffBuf[64];
static size_t sniffLen = 0;
static uint32_t sniffLastMs = 0;
static bool rxLineOpen = false;

// --- image event carry/dedup (from MMI_3G) ---
static uint8_t carry[2] = {0, 0};
static size_t carryLen = 0;
static int lastImgId = -1;
static bool lastImgPressed = false;
static uint32_t lastImgMs = 0;

// --- panel alive ---
static bool panelSeen = false;
static uint32_t lastPanelSeenMs = 0;
static uint32_t lastIllumMs = 0;

// Тест LED: чистый 8E1 (как MMI_3G). RX будет шумным, но TX кадры корректные.
static void uart8E1() {}
static void uart8N1() {}

static void endRxLine() {
  if (rxLineOpen) {
    Serial.println();
    rxLineOpen = false;
  }
}

static void printHex8(uint8_t b) {
  if (b < 0x10) Serial.print('0');
  Serial.print(b, HEX);
}

static void printStage(const char *msg) {
  if (!gVerbose) return;
  endRxLine();
  Serial.print(F("[STAGE] "));
  Serial.println(msg);
}

static void printStageAlways(const char *msg) {
  endRxLine();
  Serial.print(F("[STAGE] "));
  Serial.println(msg);
}

static const char *btnName(uint8_t id) {
  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    if (kButtons[i].id == id) return kButtons[i].name;
  }
  return "UNKNOWN";
}

static int imgPressToBtn(uint8_t c) {
  switch (c) {
    case 0x8F: return 0x38; case 0xCF: return 0x18; case 0xDF: return 0x10;
    case 0xE1: return 0x0F; case 0xE3: return 0x0E; case 0xE5: return 0x0D;
    case 0xE7: return 0x0C; case 0xE9: return 0x0B; case 0xEB: return 0x0A;
    case 0xEF: return 0x08; case 0xF1: return 0x07; case 0xF3: return 0x06;
    case 0xF5: return 0x05; case 0xF7: return 0x04; case 0xF9: return 0x03;
    case 0xFB: return 0x02; case 0xFD: return 0x01;
  }
  return -1;
}

static int imgReleaseToBtn(uint8_t c) {
  switch (c) {
    case 0x1E: return 0x38; case 0x9E: return 0x18; case 0xBE: return 0x10;
    case 0xC2: return 0x0F; case 0xC6: return 0x0E; case 0xCA: return 0x0D;
    case 0xCE: return 0x0C; case 0xD2: return 0x0B; case 0xD6: return 0x0A;
    case 0xDE: return 0x08; case 0xE2: return 0x07; case 0xE6: return 0x06;
    case 0xEA: return 0x05; case 0xEE: return 0x04; case 0xF2: return 0x03;
    case 0xF6: return 0x02; case 0xFA: return 0x01;
  }
  return -1;
}

static bool imgEvtDecode(const uint8_t *buf, size_t len, size_t i, int &id, bool &pressed) {
  if (i + 2 >= len || buf[i] != 0x67) return false;
  uint8_t b1 = buf[i + 1], b2 = buf[i + 2];
  if (b1 == 0x3E) { int v = imgPressToBtn(b2); if (v > 0) { id = v; pressed = true; return true; } }
  if (b1 == 0x3A) { int v = imgReleaseToBtn(b2); if (v > 0) { id = v; pressed = false; return true; } }
  return false;
}

static int imgFireEvents(const uint8_t *buf, size_t len) {
  uint8_t comb[80];
  size_t n = 0;
  for (size_t k = 0; k < carryLen && n < sizeof(comb); ++k) comb[n++] = carry[k];
  for (size_t k = 0; k < len && n < sizeof(comb); ++k) comb[n++] = buf[k];

  int fired = 0;
  for (size_t i = 0; i + 2 < n; ++i) {
    int id; bool pressed;
    if (!imgEvtDecode(comb, n, i, id, pressed)) continue;
    if (id == lastImgId && pressed == lastImgPressed && (millis() - lastImgMs) < 700) continue;
    lastImgId = id; lastImgPressed = pressed; lastImgMs = millis();
    fired++;

    for (size_t k = 0; k < kButtonEntryCount; ++k) {
      if (gButtons[k] && kButtons[k].id == (uint8_t)id) {
        gButtons[k]->updateTrigger((uint8_t)id, pressed);
      }
    }

    if (gVerbose) {
      endRxLine();
      Serial.print(F("[BTN-IMG] "));
      Serial.print(pressed ? F("DOWN") : F("UP"));
      Serial.print(F(" id=0x"));
      printHex8((uint8_t)id);
      Serial.print(F(" "));
      Serial.println(btnName((uint8_t)id));
    }
    i += 2;
  }

  carryLen = 0;
  for (size_t k = (n >= 2 ? n - 2 : 0); k < n; ++k) carry[carryLen++] = comb[k];
  return fired;
}

static void flushSniff() {
  if (sniffLen == 0) return;
  if (gVerbose) endRxLine();

  bool panelAck = (sniffLen == 1 && sniffBuf[0] == 0x06);
  bool allZero = true;
  for (size_t i = 0; i < sniffLen; ++i) if (sniffBuf[i]) { allZero = false; break; }

  uint8_t pingState = 0xFF;
  for (size_t i = 0; i + 2 < sniffLen; ++i) {
    if (sniffBuf[i] == 0x67 && sniffBuf[i + 1] == 0x1A) { pingState = sniffBuf[i + 2]; break; }
  }

  if (gVerbose) {
    if (panelAck) {
      Serial.println(F("[STAGE] Panel -> Arduino: ACK 06"));
    } else if (pingState != 0xFF) {
      Serial.print(F("[STAGE] Panel -> Arduino: ping/state 67 1A, state=0x"));
      printHex8(pingState);
      Serial.println();
    } else if (!allZero) {
      Serial.println(F("[STAGE] Panel -> Arduino: raw burst"));
    }
  }

  if (!panelAck && !allZero) {
    bool firstContact = (lastPanelSeenMs == 0);
    lastPanelSeenMs = millis();
    if (!panelSeen) {
      panelSeen = true;
      printStage("Panel alive");
    }
    imgFireEvents(sniffBuf, sniffLen);

    uart8E1();
    Serial3.write((uint8_t)0x06);
    Serial3.flush();
    uart8N1();
    if (gVerbose) Serial.println(F("[TX -> PANEL ACK] 06 (auto-ACK burst, 8E1)"));

    if (firstContact) {
      printStage("Panel first contact: resend init (illum)");
      delay(30);
      uart8E1(); mmi.setIllumination(gIllumination); uart8N1();
    }
  }

  sniffLen = 0;
}

static void sniffRxByte(uint8_t b) {
  uint32_t now = millis();
  if (sniffLen > 0 && (now - sniffLastMs) > 120) flushSniff();
  if (gVerbose) {
    if (!rxLineOpen) {
      Serial.print(F("[RX <- PANEL] "));
      rxLineOpen = true;
    }
    printHex8(b);
    Serial.print(' ');
  }
  if (sniffLen < sizeof(sniffBuf)) sniffBuf[sniffLen++] = b;
  sniffLastMs = now;
}

static void sniffTxFrame(const uint8_t *data, uint8_t len) {
  if (!gVerbose) return;
  endRxLine();
  Serial.print(F("[TX -> PANEL] "));
  for (uint8_t i = 0; i < len; ++i) { printHex8(data[i]); Serial.print(' '); }
  if (len == 1 && data[0] == 0x06) Serial.print(F("(ACK)"));
  Serial.println();
}

static void onMmiEvent(uint8_t code) {
  if (gVerbose) {
    endRxLine();
    Serial.print(F("[MMI-DLE] event 0x"));
    printHex8(code);
    Serial.println();
  }
  if (code == 0x35) {
    endRxLine();
    Serial.println(F("[PANEL] Ready (0x35)"));
    mmi.setIllumination(gIllumination);
  }
}

static void printHelp() {
  Serial.println(F("Commands: v=verbose toggle, bXX=set illum hex (e.g. bFF), ?=help"));
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}

  // ВАЖНО: Mmi - глобальный объект, его конструктор вызывает Serial3.begin()
  // ещё до инициализации самого Serial3 (порядок глобальных конструкторов),
  // поэтому UART остаётся не настроенным. Явно инициализируем здесь.
  Serial3.begin(9600, SERIAL_8E1);
  mmi.resetParser();
  mmi.setTapRx(sniffRxByte);
  mmi.setTapTx(sniffTxFrame);

  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    gButtons[i] = mmi.createButton(kButtons[i].id);
    gLights[i] = new MmiLight(kButtons[i].id, &mmi);
  }
  for (size_t i = 0; i < kWheelEntryCount; ++i) {
    gWheels[i] = mmi.createWheel(kWheels[i].id);
  }

  Serial.println(F("MMI lib diag ready. Default: button/wheel events only."));
  printHelp();

  delay(300);
  uart8E1(); mmi.setIllumination(gIllumination); uart8N1();
  delay(50);
  uart8E1(); mmi.enableKeys(); uart8N1();
  if (gVerbose) printStage("Boot: illumination + enableKeys sent");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'v' || c == 'V') {
      gVerbose = !gVerbose;
      endRxLine();
      Serial.print(F("Verbose: "));
      Serial.println(gVerbose ? F("ON") : F("OFF"));
    } else if (c == '?') {
      endRxLine();
      printHelp();
    } else if (c == 'b' || c == 'B') {
      // Формат: bFF / b7F / b01 (hex). Читаем до 2 hex символов.
      char hex[3] = {0, 0, 0};
      uint8_t n = 0;
      uint32_t t0 = millis();
      while (n < 2 && (millis() - t0) < 50) {
        if (!Serial.available()) continue;
        char h = (char)Serial.peek();
        bool isHex = (h >= '0' && h <= '9') || (h >= 'a' && h <= 'f') || (h >= 'A' && h <= 'F');
        if (!isHex) break;
        hex[n++] = (char)Serial.read();
      }
      if (n > 0) {
        uint8_t val = (uint8_t)strtoul(hex, nullptr, 16);
        gIllumination = val;
        uart8E1(); mmi.setIllumination(gIllumination); uart8N1();
        endRxLine();
        Serial.print(F("[ILLUM] set to 0x"));
        printHex8(gIllumination);
        Serial.println();
      }
    }
  }

  mmi.update(onMmiEvent);

  if (sniffLen > 0 && (millis() - sniffLastMs) > 120) flushSniff();

  // Периодический пинг/подсветка - держим панель в активном состоянии.
  if (panelSeen && (millis() - lastIllumMs) > 650) {
    lastIllumMs = millis();
    uart8E1(); mmi.setIllumination(gIllumination); uart8N1();
  }

  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    MmiButton *btn = gButtons[i];
    if (!btn) continue;
    bool pressedNow = btn->isPressed() || btn->isHeld();
    if (pressedNow != gLastPressed[i]) {
      endRxLine();
      Serial.print(kButtons[i].name);
      Serial.println(pressedNow ? F(" pressed") : F(" released"));

      if (gLights[i]) {
        uart8E1(); gLights[i]->set(pressedNow); uart8N1();
      }
      if (gVerbose) {
        Serial.print(F("[LIGHT] id=0x"));
        printHex8(kButtons[i].id);
        Serial.println(pressedNow ? F(" ON") : F(" OFF"));
      }
      gLastPressed[i] = pressedNow;
    }
  }

  for (size_t i = 0; i < kWheelEntryCount; ++i) {
    MmiWheel *wheel = gWheels[i];
    if (!wheel) continue;
    if (wheel->wasTurned()) {
      endRxLine();
      Serial.print(kWheels[i].name);
      Serial.print(F(" "));
      int8_t amount = wheel->getAmount();
      if (amount > 0) Serial.print('+');
      Serial.println((int)amount);
    }
  }
}
