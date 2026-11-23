#include "arduinoMmi.h"

// Минимальный тест с vendored arduinoMMI.
// Цель: подсветка панели + распознавание нажатий (DLE 30/31 и image 67 3E/3A) + подсветка кнопок.
//
// Подключение (Arduino Mega 2560):
//   MMI TX -> Serial3 RX3 (15)
//   MMI RX -> Serial3 TX3 (14)
//   GND общий
// Важно: в рабочем MMI_3G на RX был аппаратный инвертор UART.

static constexpr uint8_t MMI_BUTTON_COUNT = 17;
static constexpr uint8_t MMI_WHEEL_COUNT = 2;
static constexpr uint8_t MMI_BUFFER_SIZE = 32;
static constexpr uint8_t MMI_ILLUMINATION = 0xFF;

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

Mmi mmi(&Serial3, SERIAL_8N1, MMI_BUFFER_SIZE, MMI_BUTTON_COUNT, MMI_WHEEL_COUNT);
MmiButton *gButtons[kButtonEntryCount] = {nullptr};
MmiLight  *gLights[kButtonEntryCount]  = {nullptr};
bool gLastPressed[kButtonEntryCount] = {false};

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

// --- panel alive / illumination ---
static uint32_t lastPanelAliveMs = 0;
static uint32_t lastIllumMs = 0;
static bool panelSeen = false;
static uint32_t lastPanelSeenMs = 0;
static uint32_t panelFirstSeenMs = 0;

// --- optional keep-alive, like MMI_3G default ---
// 0x30 keepalive может мешать на 8E1 без инвертора; пробуем только periodic illum.
static bool gKeepAlive30 = false;
static uint32_t lastKeepAliveMs = 0;

// --- LED sweep diagnostic ---
static bool gLedSweepDone = false;
static bool gLedSweepActive = false;
static uint8_t gLedSweepIdx = 0;
static uint32_t gLedSweepNextMs = 0;
static bool gLedSweepOn = false;

// RX лучше читается на 8N1, но DLE TX панель понимает на 8E1 (без инвертора на RX).
// Хак: временно переключаем UART на 8E1 для DLE-команд, потом обратно на 8N1.
static void uart8E1() { mmi.reconfigure(9600, SERIAL_8E1); delay(2); }
static void uart8N1() { Serial3.flush(); delay(2); mmi.reconfigure(9600, SERIAL_8N1); }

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

    endRxLine();
    Serial.print(F("[BTN-IMG] "));
    Serial.print(pressed ? F("DOWN") : F("UP"));
    Serial.print(F(" id=0x"));
    printHex8((uint8_t)id);
    Serial.print(F(" "));
    Serial.print(btnName((uint8_t)id));
    Serial.print(F("  raw: "));
    for (size_t j = i; j < n && j < i + 3; ++j) { printHex8(comb[j]); Serial.print(' '); }
    Serial.println();
    i += 2;
  }

  carryLen = 0;
  for (size_t k = (n >= 2 ? n - 2 : 0); k < n; ++k) carry[carryLen++] = comb[k];
  return fired;
}

static void flushSniff() {
  if (sniffLen == 0) return;
  endRxLine();

  bool panelAck = (sniffLen == 1 && sniffBuf[0] == 0x06);
  bool allZero = true;
  for (size_t i = 0; i < sniffLen; ++i) if (sniffBuf[i]) { allZero = false; break; }

  // Распознаем ping 67 1A <state> ...
  uint8_t pingState = 0xFF;
  for (size_t i = 0; i + 2 < sniffLen; ++i) {
    if (sniffBuf[i] == 0x67 && sniffBuf[i + 1] == 0x1A) { pingState = sniffBuf[i + 2]; break; }
  }

  if (panelAck) {
    Serial.println(F("[STAGE] Panel -> Arduino: ACK 06"));
  } else if (pingState != 0xFF) {
    Serial.print(F("[STAGE] Panel -> Arduino: ping/state 67 1A, state=0x"));
    printHex8(pingState);
    Serial.println();
  } else if (!allZero) {
    Serial.println(F("[STAGE] Panel -> Arduino: raw burst"));
  }

  if (!panelAck && !allZero) {
    bool firstContact = (lastPanelSeenMs == 0);
    lastPanelSeenMs = millis();
    lastPanelAliveMs = millis();
    if (!panelSeen) {
      panelSeen = true;
      panelFirstSeenMs = millis();
      printStage("Panel alive: enabling periodic illum");
    }
    imgFireEvents(sniffBuf, sniffLen);

    // ACK на не-ACK bursts, как в MMI_3G sniff.
    Serial3.write((uint8_t)0x06);
    Serial.println(F("[TX -> PANEL ACK] 06 (auto-ACK burst)"));

    // Если Arduino стартовал раньше панели - повторяем init один раз.
    if (firstContact) {
      printStage("Panel first contact: resend init (illum + enableKeys) via 8E1");
      delay(30);
      uart8E1(); mmi.setIllumination(MMI_ILLUMINATION); uart8N1();
      delay(50);
      uart8E1(); mmi.enableKeys(); uart8N1();
    }
  }

  sniffLen = 0;
}

static void sniffRxByte(uint8_t b) {
  uint32_t now = millis();
  if (sniffLen > 0 && (now - sniffLastMs) > 120) flushSniff();
  if (!rxLineOpen) {
    Serial.print(F("[RX <- PANEL] "));
    rxLineOpen = true;
  }
  printHex8(b);
  Serial.print(' ');
  if (sniffLen < sizeof(sniffBuf)) sniffBuf[sniffLen++] = b;
  sniffLastMs = now;
}

static void sniffTxFrame(const uint8_t *data, uint8_t len) {
  endRxLine();
  Serial.print(F("[TX -> PANEL] "));
  for (uint8_t i = 0; i < len; ++i) { printHex8(data[i]); Serial.print(' '); }
  if (len == 1 && data[0] == 0x06) Serial.print(F("(ACK)"));
  Serial.println();
}

static void onMmiEvent(uint8_t code) {
  endRxLine();
  Serial.print(F("[MMI-DLE] event 0x"));
  printHex8(code);
  Serial.println();
  if (code == 0x35) {
    printStage("DLE 0x35 received: panel activated, set illumination");
    mmi.setIllumination(MMI_ILLUMINATION);
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}

  // RX читаем на 8N1 (чище 67 3E/3A), DLE TX шлём на 8E1 временно.
  mmi.reconfigure(9600, SERIAL_8N1);
  mmi.setTapRx(sniffRxByte);
  mmi.setTapTx(sniffTxFrame);

  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    gButtons[i] = mmi.createButton(kButtons[i].id);
    gLights[i] = new MmiLight(kButtons[i].id, &mmi);
  }

  Serial.println();
  Serial.println(F("=== MMI lib diag ==="));
  Serial.println(F("Port: Serial3 RX3=15 TX3=14, RX=8N1 TX(DLE)=8E1 hack"));
  Serial.println(F("DLE parser: arduinoMMI. Image events: 67 3E/3A decoder."));

  delay(300);
  printStage("Boot: send illumination (DLE 60 FF) via 8E1");
  uart8E1(); mmi.setIllumination(MMI_ILLUMINATION); uart8N1();
  delay(50);
  printStage("Boot: send enableKeys (DLE 70 12) via 8E1");
  uart8E1(); mmi.enableKeys(); uart8N1();

  printStage("Waiting for panel...");
}

void loop() {
  mmi.update(onMmiEvent);

  if (sniffLen > 0 && (millis() - sniffLastMs) > 120) flushSniff();

  // Периодическая подсветка + keep-alive. DLE TX шлём через 8E1 хак.
  if (panelSeen && (millis() - lastIllumMs) > 650) {
    lastIllumMs = millis();
    uart8E1(); mmi.setIllumination(MMI_ILLUMINATION); uart8N1();
  }
  if (gKeepAlive30 && (millis() - lastKeepAliveMs) > 200) {
    lastKeepAliveMs = millis();
    Serial3.write((uint8_t)0x30);
  }

  // Диагностика LED: через 5с после первого контакта по очереди зажигаем все кнопки.
  if (panelSeen && !gLedSweepDone && !gLedSweepActive && (millis() - panelFirstSeenMs) > 5000) {
    gLedSweepActive = true;
    gLedSweepIdx = 0;
    gLedSweepOn = false;
    gLedSweepNextMs = millis();
    printStage("LED sweep start: cycling all button LEDs");
  }
  if (gLedSweepActive && (int32_t)(millis() - gLedSweepNextMs) >= 0) {
    if (!gLedSweepOn) {
      if (gLedSweepIdx >= kButtonEntryCount) {
        gLedSweepActive = false;
        gLedSweepDone = true;
        printStage("LED sweep done");
      } else {
        uint8_t id = kButtons[gLedSweepIdx].id;
        endRxLine();
        Serial.print(F("[LED-SWEEP] ON  id=0x")); printHex8(id);
        Serial.print(' '); Serial.println(btnName(id));
        uart8E1(); mmi.setLight(id, true); uart8N1();
        gLedSweepOn = true;
        gLedSweepNextMs = millis() + 700;
      }
    } else {
      uint8_t id = kButtons[gLedSweepIdx].id;
      endRxLine();
      Serial.print(F("[LED-SWEEP] OFF id=0x")); printHex8(id);
      Serial.print(' '); Serial.println(btnName(id));
      uart8E1(); mmi.setLight(id, false); uart8N1();
      gLedSweepOn = false;
      gLedSweepIdx++;
      gLedSweepNextMs = millis() + 200;
    }
  }

  // Зеркалим состояние кнопок на подсветку рядом с кнопкой.
  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    MmiButton *btn = gButtons[i];
    if (!btn) continue;
    bool pressedNow = btn->isPressed() || btn->isHeld();
    if (pressedNow != gLastPressed[i]) {
      endRxLine();
      Serial.print(F("[BTN] "));
      Serial.print(pressedNow ? F("DOWN") : F("UP  "));
      Serial.print(F(" id=0x"));
      printHex8(kButtons[i].id);
      Serial.print(' ');
      Serial.println(kButtons[i].name);

      if (gLights[i]) {
        uart8E1(); gLights[i]->set(pressedNow); uart8N1();
        Serial.print(F("[LIGHT] id=0x"));
        printHex8(kButtons[i].id);
        Serial.println(pressedNow ? F(" ON") : F(" OFF"));
      }
      gLastPressed[i] = pressedNow;
    }
  }
}
