#include "arduinoMmi.h"

// MMI 3G / E380 panel diag.
// Core RX/TX logic is the same as mmi_raw_diag (which works):
//   boot: illumination + enableKeys
//   panel answers -> ACK, on 0x79 -> enableKeys again
//   on 0x35 -> "PANEL READY"
// Buttons / wheels / lights go through the arduinoMMI library objects.
//
// Mega 2560: MMI TX -> RX3 (15), MMI RX -> TX3 (14), common GND.
// NOTE: MMI_3G reference used SERIAL_8E1 + hardware RX inverter.

static uint8_t gIllumination = 0xFF;
static bool gVerbose = false;

// LED-зеркало (68 xx <id> на нажатие). Можно выключить командой x, чтобы
// панель не слала в ответ свои LED-кадры (67 5E ... / обрывки 67 F2 xx) —
// это нужно для чистого захвата кадров колёс.
static bool gLedMirror = true;

// Кадрирование UART: 8E1 (как в референсе) или 8N2 (в MMI_3G один и тот же
// кадр читался по-разному при 8E1/8N2). Переключается командой f.
static bool gUart8N2 = false;
static uint32_t gUartMode = SERIAL_8E1;

// ---------------- button / wheel tables ----------------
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

// Library object is created in setup(): its constructor calls Serial3.begin(),
// which must not happen before Serial3 itself is initialized.
static Mmi *gMmi = nullptr;
static MmiButton *gButtons[kButtonEntryCount] = {nullptr};
static MmiLight  *gLights[kButtonEntryCount]  = {nullptr};
static MmiWheel  *gWheels[kWheelEntryCount]  = {nullptr};
static bool gLastPressed[kButtonEntryCount] = {false};

// LED на нажатие: панель принимает 68 xx <id> не всегда и не мгновенно после
// события (в sweep68 кадры идут размеренно). Поэтому ставим в очередь с
// задержкой и повторяем, пока кнопка "держится".
static bool gLedActive[kButtonEntryCount] = {false};
static bool gLedOn[kButtonEntryCount] = {false};
static bool gLedLogged[kButtonEntryCount] = {false};
static uint32_t gLedNextMs[kButtonEntryCount] = {0};
static constexpr uint16_t kLedDelayMs = 60;
static constexpr uint16_t kLedRefreshMs = 150;
static int16_t gWheelPending[kWheelEntryCount] = {0};
static uint16_t gWheelFrame[kWheelEntryCount] = {0};  // (type<<8)|dir последнего кадра

// Типы event-кадров панели: 67 <type> [<unit-код>] ...
static constexpr uint8_t kEvtTypePress     = 0x3E;
static constexpr uint8_t kEvtTypeRelease   = 0x3A;
// Шайбы (наблюдено при вращении): 2-й байт = тип, 3-й байт = направление
// (FD / FB), 4-й байт — контрольный/служебный.
//   BE -> большая шайба, FA -> малая шайба
//   F2 -> НЕ шайба: фоновые кадры состояния панели (идут и без вращения)
static constexpr uint8_t kWheelTypeBig       = 0xBE;
static constexpr uint8_t kWheelTypeSmall     = 0xFA;
static constexpr uint8_t kNoiseTypeState     = 0xF2;
static constexpr uint8_t kWheelDirPlus       = 0xFD;
static constexpr uint8_t kWheelDirMinus      = 0xFB;

// LED-кнопки: 68 01 <id> зажигает светодиод, но его яркость задаётся
// отдельно командой 64 99 01 (setHighlightLevel). Без неё светодиоды
// светят "в ноль" — поэтому нажимаем и ничего не видно.
// ВАЖНО: 64 99 01 панель не ACK-ает, а при передаче в ответ на 0x35 вешалась,
// поэтому шлём ТОЛЬКО на старте (и по команде h), не по событиям.
static constexpr uint8_t kHighlightLevel = 0x99;

// Любая команда может "потеряться" (в референсе 2 включения из 10).
// Поэтому LED/яркость шлём несколько раз подряд.
static constexpr uint8_t kTxRepeat = 3;

// Авто-отпуск: панель не всегда присылает release по кнопке (особенно без
// инвертора). Если по кнопке давно не было событий — считаем, что отпущена,
// иначе повторное нажатие никогда не сработает.
static bool gBtnDown[kButtonEntryCount] = {false};
static uint32_t gBtnLastEventMs[kButtonEntryCount] = {0};
static constexpr uint32_t kAutoReleaseMs = 160;

// ---------------- DLE parser state (same as mmi_raw_diag) ----------------
static uint8_t payload[64];
static uint8_t payloadLen = 0;
static bool inFrame = false;
static bool prevDle = false;
static bool waitCrc = false;

static uint8_t burst[64];
static uint8_t burstLen = 0;
static uint32_t lastRxMs = 0;
static uint32_t lastPanelSeenMs = 0;
static uint32_t lastPanelRxMs = 0;
static bool panelSeen = false;
static bool rxLineOpen = false;
static bool gSuppressAck = false;
// Скорый разбор бурста, как только в нём появился завершённый event-кадр:
// фон панели (67 F2 xx) идёт непрерывно и не даёт сработать таймауту тишины.
static bool gFlushDue = false;
static uint32_t gFlushDueMs = 0;
static uint32_t burstStartMs = 0;

// Keep-alive: панель надо кормить байтом 0x30 каждые 200 мс (как в MMI_3G),
// иначе она замолкает и перестаёт присылать события/кадры колёс.
static bool gKeepAlive = true;
static const uint32_t kKaIntervalMs = 200;
static uint32_t gKaNextMs = 0;
static uint32_t gKaLogMs = 0;

// Illum-цикл 650 мс: панель ждёт периодический 60 <яркость> как "я жив"
// (KeyPanelPlayer$KeepPlayingSignal: sleep(650) + setIllumination).
// Без него панель через ~5-7 с засыпает / гасит подсветку.
static bool gIllumPing = true;
static const uint32_t kIllumPingMs = 650;
static uint32_t gIllumNextMs = 0;
static uint32_t gIllumLogMs = 0;

// ---------------- image event carry/dedup ----------------
static uint8_t carry[2] = {0, 0};
static size_t carryLen = 0;
static int lastImgId = -1;
static bool lastImgPressed = false;
static uint32_t lastImgMs = 0;

// ---------------- output helpers ----------------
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

static void vstage(const __FlashStringHelper *msg) {
  if (!gVerbose) return;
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

// ---------------- TX ----------------
static void txAck(bool logIt = true) {
  Serial3.write((uint8_t)0x06);
  if (gVerbose && logIt) {
    endRxLine();
    Serial.println(F("[TX -> PANEL ACK] 06"));
  }
}

static void txIllumination(bool forceLog = false) {
  gMmi->setIllumination(gIllumination);
  gIllumNextMs = millis() + kIllumPingMs;
  if (gVerbose && (forceLog || (uint32_t)(millis() - gIllumLogMs) >= 2000)) {
    gIllumLogMs = millis();
    endRxLine();
    Serial.print(F("[TX -> PANEL illum] 60 "));
    printHex8(gIllumination);
    Serial.println();
  }
}

static void txEnableKeys() {
  if (gVerbose) {
    endRxLine();
    Serial.println(F("[TX -> PANEL enableKeys] 70 12"));
  }
  gMmi->enableKeys();
}

static void txHighlight() {
  for (uint8_t n = 0; n < kTxRepeat; ++n) gMmi->setHighlightLevel(kHighlightLevel);
  endRxLine();
  Serial.println(F("[TX -> PANEL highlight] 64 99 01 x3 (LED brightness)"));
}

static void panelReady() {
  panelSeen = true;
  lastPanelSeenMs = millis();
  endRxLine();
  Serial.println(F("[PANEL] READY (0x35) - keys enabled"));
  txIllumination(true);
}

// ---------------- library state feeding ----------------
static void setButton(uint8_t id, bool pressed) {
  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    if (gButtons[i] && kButtons[i].id == id) {
      gBtnDown[i] = pressed;
      gBtnLastEventMs[i] = millis();
      gButtons[i]->updateTrigger(id, pressed);
    }
  }
}

static void setWheel(uint8_t id, int8_t amount, uint8_t frameType = 0, uint8_t frameDir = 0) {
  for (size_t i = 0; i < kWheelEntryCount; ++i) {
    if (gWheels[i] && kWheels[i].id == id) {
      int16_t v = gWheelPending[i] + amount;
      if (v > 127) v = 127;
      if (v < -127) v = -127;
      gWheelPending[i] = v;
      if (frameType) gWheelFrame[i] = ((uint16_t)frameType << 8) | frameDir;
    }
  }
}

// LED кнопки: 68 01/00 <id>, повторяем (одиночный кадр часто теряется).
static void txLed(uint8_t id, bool on) {
  for (uint8_t n = 0; n < kTxRepeat; ++n) gMmi->setLight(id, on);
}

// ---- LED sweep: по очереди мигаем всеми кнопками (как sweep68 в MMI_3G) ----
static bool gLedSweep = false;
static size_t gLedSweepPos = 0;
static uint8_t gLedSweepPhase = 0;
static uint32_t gLedSweepNextMs = 0;

static void ledSweepStart() {
  gLedSweep = true;
  gLedSweepPos = 0;
  gLedSweepPhase = 0;
  gLedSweepNextMs = millis() + 300;
  for (uint8_t n = 0; n < kTxRepeat; ++n) gMmi->setIllumination(gIllumination);
  for (uint8_t n = 0; n < kTxRepeat; ++n) gMmi->setHighlightLevel(kHighlightLevel);
  endRxLine();
  Serial.println(F("[LEDTEST] start: each button blinks 400 ms (illum + 64 99 01 sent)"));
}

static void ledSweepTick() {
  if (!gLedSweep) return;
  if ((int32_t)(millis() - gLedSweepNextMs) < 0) return;

  if (gLedSweepPos >= kButtonEntryCount) {
    gLedSweep = false;
    endRxLine();
    Serial.println(F("[LEDTEST] done"));
    return;
  }

  uint8_t id = kButtons[gLedSweepPos].id;
  if (gLedSweepPhase == 0) {
    gMmi->setIllumination(gIllumination);
    txLed(id, true);
    endRxLine();
    Serial.print(F("[LEDTEST] ON  0x"));
    printHex8(id);
    Serial.print(' ');
    Serial.println(kButtons[gLedSweepPos].name);
    gLedSweepPhase = 1;
    gLedSweepNextMs = millis() + 400;
  } else {
    txLed(id, false);
    gLedSweepPhase = 0;
    ++gLedSweepPos;
    gLedSweepNextMs = millis() + 250;
  }
}

// ---------------- image events (67 3E/3A + список unit-кодов) ----------------
static bool isValidBtnId(uint8_t id) {
  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    if (kButtons[i].id == id) return true;
  }
  return false;
}

// Event-кадр: 0x67 [3E|3A] <unit-код> <unit-код> ... 0x00
// Каждый unit-код сам кодирует press/release:
//   press   = 0xFF - 2*id   (нечётный)
//   release = 0xFE - 4*id   (чётный)
// Поэтому разбираем весь список, а не только 3-й байт.
static bool decodeUnitCode(uint8_t c, bool &pressed, uint8_t &id) {
  uint8_t d1 = (uint8_t)(0xFE - c);
  if ((d1 & 0x03) == 0) {
    uint8_t t = (uint8_t)(d1 >> 2);
    if (isValidBtnId(t)) { id = t; pressed = false; return true; }
  }
  uint8_t d2 = (uint8_t)(0xFF - c);
  if ((d2 & 0x01) == 0) {
    uint8_t t = (uint8_t)(d2 >> 1);
    if (isValidBtnId(t)) { id = t; pressed = true; return true; }
  }
  return false;
}

// NEXT (0x10) — особая клавиша: на этой панели её код приходит и как
// "press NEXT" для клавиш RADIO/NAME/NAV/INFO/TOP_LEFT/RETURN, а настоящий
// кадр этой клавиши выглядит так же. Поэтому press NEXT держим в ожидании:
// если рядом придёт release-образ другой клавиши, считаем, что нажата она;
// если не придёт — это действительно NEXT.
static bool gNextPending = false;
static uint32_t gNextPendingMs = 0;
static constexpr uint32_t kNextPendingMs = 700;

static void fireUnitEventNow(uint8_t id, bool pressed, const uint8_t *frame = nullptr, size_t flen = 0) {
  if (id == (uint8_t)lastImgId && pressed == lastImgPressed && (millis() - lastImgMs) < 120) return;
  lastImgId = id; lastImgPressed = pressed; lastImgMs = millis();

  setButton(id, pressed);
  if (gVerbose) {
    endRxLine();
    Serial.print(F("[BTN-IMG] "));
    if (frame && flen) {
      for (size_t k = 0; k < flen; ++k) { printHex8(frame[k]); Serial.print(' '); }
      Serial.print(F("=> "));
    }
    Serial.print(pressed ? F("DOWN") : F("UP"));
    Serial.print(F(" id=0x"));
    printHex8(id);
    Serial.print(' ');
    Serial.println(btnName(id));
  }
}

static void fireUnitEvent(uint8_t id, bool pressed, const uint8_t *frame = nullptr, size_t flen = 0) {
  if (pressed && id == 0x10) {
    // Возможно, это не NEXT, а код клавиши RADIO/NAME/NAV/... — подождём.
    gNextPending = true;
    gNextPendingMs = millis();
    return;
  }
  if (pressed) gNextPending = false;  // нажата конкретная клавиша
  fireUnitEventNow(id, pressed, frame, flen);
}

static void imgFireEvents(const uint8_t *buf, size_t len) {
  uint8_t comb[80];
  size_t n = 0;
  for (size_t k = 0; k < carryLen && n < sizeof(comb); ++k) comb[n++] = carry[k];
  for (size_t k = 0; k < len && n < sizeof(comb); ++k) comb[n++] = buf[k];

  size_t i = 0;
  while (i + 1 < n) {
    if (comb[i] != 0x67) { ++i; continue; }

    uint8_t type = comb[i + 1];

    // Кадр заканчивается на 0x00, на следующем 0x67 или на конце burst.
    size_t end = n;
    for (size_t k = i + 2; k < n; ++k) {
      if (comb[k] == 0x00 || comb[k] == 0x67) { end = k; break; }
    }
    if (end > i + 2 + 4) end = i + 2 + 4;  // защита от мусора

    if (type == kEvtTypePress || type == kEvtTypeRelease) {
      if (i + 2 < end) {
        bool pressed; uint8_t id;
        if (decodeUnitCode(comb[i + 2], pressed, id) && pressed == (type == kEvtTypePress)) {
          fireUnitEvent(id, pressed, comb + i, end - i);
        }
      }
    } else if (type == kWheelTypeBig || type == kWheelTypeSmall) {
      if (i + 2 < end) {
        uint8_t dir = comb[i + 2];
        uint8_t wheelId = (type == kWheelTypeBig) ? 0x50 : 0x40;
        if (dir == kWheelDirPlus)       setWheel(wheelId, +1, type, dir);
        else if (dir == kWheelDirMinus) setWheel(wheelId, -1, type, dir);
        else if (gVerbose) {
          endRxLine();
          Serial.print(F("[EVT-RAW] "));
          for (size_t j = i; j < end; ++j) { printHex8(comb[j]); Serial.print(' '); }
          Serial.println();
        }
      }
    } else if (type == kNoiseTypeState) {
      // Фон панели — 67 F2 xx. Но у NAME release-образ выглядит как 67 F2 DF:
      // принимаем его только если прямо перед этим был press NEXT.
      bool dcPressed = false;
      uint8_t dcId = 0;
      if (gNextPending && i + 2 < end && comb[i + 2] == 0xDF &&
          decodeUnitCode(type, dcPressed, dcId) && !dcPressed) {
        fireUnitEvent(dcId, true, comb + i, end - i);
      }
    } else {
      // Часть клавиш панель шлёт НЕ press-образом, а release-образом этой же
      // клавиши + press NEXT (RADIO -> 67 9E DF, NAME -> 67 F2 DF 09,
      // NAV -> 67 EA DF, ...). Считаем такой кадр нажатием этой клавиши.
      bool dcPressed = false;
      uint8_t dcId = 0;
      if (gNextPending && i + 2 < end && comb[i + 2] == 0xDF &&
          decodeUnitCode(type, dcPressed, dcId) && !dcPressed) {
        fireUnitEvent(dcId, true, comb + i, end - i);
      } else if (gVerbose) {
        endRxLine();
        Serial.print(F("[EVT-RAW] "));
        for (size_t j = i; j < end; ++j) { printHex8(comb[j]); Serial.print(' '); }
        Serial.println();
      }
    }
    i = end;
  }

  carryLen = 0;
  for (size_t k = (n >= 2 ? n - 2 : 0); k < n; ++k) carry[carryLen++] = comb[k];
}

// ---------------- RX frame / burst handling ----------------
static void handlePayload(const uint8_t *p, uint8_t len) {
  if (len == 0) return;

  if (p[0] == 0x79) {                  // panel woke up
    vstage(F("Panel -> Arduino: WAKEUP 0x79"));
    txEnableKeys();
    return;
  }
  if (p[0] == 0x35) {                  // keys enabled (answer to 70 12)
    panelReady();
    return;
  }
  if ((p[0] == 0x30 || p[0] == 0x31) && len > 1) {
    setButton(p[1], p[0] == 0x30);
    return;
  }
  if ((p[0] == 0x40 || p[0] == 0x41) && len > 1) {
    setWheel(0x40, (int8_t)(p[1] * (p[0] == 0x40 ? 1 : -1)));
    return;
  }
  if ((p[0] == 0x50 || p[0] == 0x51) && len > 1) {
    setWheel(0x50, (int8_t)(p[1] * (p[0] == 0x50 ? 1 : -1)));
    return;
  }
}

static void onFrameEnd() {
  txAck();

  if (gVerbose) {
    endRxLine();
    Serial.print(F("[RX FRAME] "));
    for (uint8_t i = 0; i < payloadLen; ++i) { printHex8(payload[i]); Serial.print(' '); }
    Serial.println();
  }

  handlePayload(payload, payloadLen);

  payloadLen = 0;
  inFrame = false;
  waitCrc = false;
  prevDle = false;
  burstLen = 0;
}

// Burst состоит только из фоновых кадров панели (67 F2 xx) и ACK-байтов —
// такие панель шлёт постоянно, в том числе без нажатий/вращения.
static bool burstIsOnlyStateNoise() {
  uint8_t i = 0;
  bool any = false;
  while (i < burstLen) {
    if (burst[i] == 0x7E || burst[i] == 0x06) { ++i; continue; }
    if (i + 1 < burstLen && burst[i] == 0x67 && burst[i + 1] == kNoiseTypeState) {
      any = true;
      i += 2;
      while (i < burstLen && burst[i] != 0x00 && burst[i] != 0x67) ++i;
      if (i < burstLen && burst[i] == 0x00) ++i;
      continue;
    }
    return false;
  }
  return any;
}

static void flushBurst() {
  gFlushDue = false;
  if (burstLen == 0) return;

  bool noise = burstIsOnlyStateNoise();

  if (gVerbose && !noise) {
    endRxLine();
    Serial.print(F("[RX +"));
    Serial.print(burstStartMs);
    Serial.print(F("] "));
    for (uint8_t i = 0; i < burstLen; ++i) { printHex8(burst[i]); Serial.print(' '); }
    Serial.println();
  }

  bool panelAck = (burstLen == 1 && (burst[0] == 0x06 || burst[0] == 0x7E));
  // Панель может ответить серией 7E — это тоже ACK, отвечать на него нельзя,
  // иначе получается пинг-понг 06/7E и линия забивается мусором.
  if (!panelAck) {
    panelAck = true;
    for (uint8_t i = 0; i < burstLen; ++i) {
      if (burst[i] != 0x7E && burst[i] != 0x06) { panelAck = false; break; }
    }
  }
  bool allZero = true;
  for (uint8_t i = 0; i < burstLen; ++i) if (burst[i]) { allZero = false; break; }

  uint8_t pingState = 0xFF;
  for (uint8_t i = 0; i + 2 < burstLen; ++i) {
    if (burst[i] == 0x67 && burst[i + 1] == 0x1A) { pingState = burst[i + 2]; break; }
  }

  if (gVerbose && !noise) {
    if (panelAck) {
      Serial.println(F("[STAGE] Panel -> Arduino: ACK 06"));
    } else if (pingState != 0xFF) {
      Serial.print(F("[STAGE] Panel -> Arduino: ping 67 1A, state=0x"));
      printHex8(pingState);
      Serial.println();
    } else if (!allZero) {
      Serial.println(F("[STAGE] Panel -> Arduino: raw burst"));
    }
  }

  if (!panelAck && !allZero) {
    bool firstContact = (lastPanelSeenMs == 0);
    lastPanelSeenMs = millis();
    panelSeen = true;

    imgFireEvents(burst, burstLen);

    // Same as mmi_raw_diag: ACK any non-ACK burst from the panel.
    // Если по событию уже был fast-ACK, второй раз не шлём.
    if (!gSuppressAck) txAck(!noise);
    gSuppressAck = false;

    if (firstContact) {
      vstage(F("Panel first contact: resend illum"));
      delay(30);
      txIllumination();
    }
  }

  burstLen = 0;
}

static void pollRx() {
  while (Serial3.available()) {
    uint8_t b = Serial3.read();
    lastRxMs = millis();
    lastPanelRxMs = lastRxMs;

    if (burstLen < sizeof(burst)) {
      if (burstLen == 0) burstStartMs = millis();
      burst[burstLen++] = b;
    }

    // Завершённый event-кадр (67 3E/3A/FA/BE xx) уже в буфере — назначаем
    // разбор через 12 мс (успеет дойти 4-й байт), не дожидаясь тишины.
    if (burstLen >= 3 && burst[burstLen - 3] == 0x67) {
      uint8_t t = burst[burstLen - 2];
      if (t == kEvtTypePress || t == kEvtTypeRelease ||
          t == kWheelTypeBig || t == kWheelTypeSmall) {
        gFlushDueMs = millis() + 12;
        gFlushDue = true;
      }
    }

    // Fast-ACK: как в MMI_3G — на событие кнопки отвечаем сразу, не ждём
    // конца burst, иначе панель может замолчать.
    if (burstLen >= 3 && !gSuppressAck && burst[burstLen - 3] == 0x67) {
      uint8_t c1 = burst[burstLen - 2], c2 = burst[burstLen - 1];
      bool pressed; uint8_t id;
      bool isKey = (c1 == 0x3E || c1 == 0x3A) && decodeUnitCode(c2, pressed, id) &&
                   ((c1 == 0x3A) == pressed);
      // Кадр шайбы 67 FA/BE FD/FB: подтверждаем сразу по байту направления.
      // Без этого ACK уходил только через 120 мс простоя, и панель "замолкала"
      // между щелчками.
      bool isWheel = (c1 == kWheelTypeBig || c1 == kWheelTypeSmall) &&
                     (c2 == kWheelDirPlus || c2 == kWheelDirMinus);
      if (isKey || isWheel) {
        Serial3.write((uint8_t)0x06);
        gSuppressAck = true;
        if (gVerbose) {
          endRxLine();
          Serial.print(F("[TX -> PANEL] 06 (fast ACK "));
          Serial.print(isWheel ? F("wheel") : F("event"));
          Serial.println(F(")"));
        }
      }
    }

    if (waitCrc) {
      onFrameEnd();
      continue;
    }

    if (prevDle) {
      prevDle = false;
      if (b == 0x02) {
        inFrame = true;
        payloadLen = 0;
        continue;
      }
      if (b == 0x03 && inFrame) {
        waitCrc = true;
        continue;
      }
      if (b == 0x10 && inFrame && payloadLen < sizeof(payload)) {
        payload[payloadLen++] = 0x10;  // DLE stuffing
        continue;
      }
      continue;
    }

    if (b == 0x10) {
      prevDle = true;
      continue;
    }

    if (inFrame && payloadLen < sizeof(payload)) {
      payload[payloadLen++] = b;
    }
  }

  // Разбираем бурст: либо по скорому сроку (в нём есть event-кадр), либо
  // по тишине на линии.
  if (burstLen > 0) {
    const uint32_t idleTimeout = gSuppressAck ? 30 : 120;
    bool due = gFlushDue && (int32_t)(millis() - gFlushDueMs) >= 0;
    if (due || (millis() - lastRxMs) > idleTimeout) flushBurst();
  }
}

// ---------------- console ----------------
static void printHelp() {
  Serial.println(F("Commands: v=verbose, s=LED sweep (all buttons), h=LED brightness 64 99 01, e=enableKeys 70 12, k=ka 0x30, i=illum-ping, bXX=illum hex (bFF), x=LED-mirror on/off, f=UART 8E1/8N2, ?=help"));
}

static void handleConsole() {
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
    } else if (c == 'k' || c == 'K') {
      gKeepAlive = !gKeepAlive;
      endRxLine();
      Serial.print(F("Keep-alive 0x30: "));
      Serial.println(gKeepAlive ? F("ON (200 ms)") : F("OFF"));
    } else if (c == 'i' || c == 'I') {
      gIllumPing = !gIllumPing;
      endRxLine();
      Serial.print(F("Illum-ping 60 xx: "));
      Serial.println(gIllumPing ? F("ON (650 ms)") : F("OFF"));
    } else if (c == 'h' || c == 'H') {
      txHighlight();
    } else if (c == 'e' || c == 'E') {
      txEnableKeys();
    } else if (c == 's' || c == 'S') {
      ledSweepStart();
    } else if (c == 'x' || c == 'X') {
      gLedMirror = !gLedMirror;
      if (!gLedMirror) {
        for (size_t i = 0; i < kButtonEntryCount; ++i) gLedActive[i] = false;
      }
      endRxLine();
      Serial.print(F("LED-mirror (68 xx на нажатие): "));
      Serial.println(gLedMirror ? F("ON") : F("OFF (чистый захват кадров)"));
    } else if (c == 'f' || c == 'F') {
      gUart8N2 = !gUart8N2;
      gUartMode = gUart8N2 ? (uint32_t)SERIAL_8N2 : (uint32_t)SERIAL_8E1;
      if (gMmi) gMmi->reconfigure(9600, (uint8_t)gUartMode);
      else Serial3.begin(9600, (uint8_t)gUartMode);
      // сброс своего парсера: после смены кадрирования старые хвосты невалидны
      prevDle = false;
      inFrame = false;
      waitCrc = false;
      payloadLen = 0;
      burstLen = 0;
      gFlushDue = false;
      carryLen = 0;
      carry[0] = carry[1] = 0;
      lastImgId = -1;
      endRxLine();
      Serial.print(F("[UART] режим -> "));
      Serial.println(gUart8N2 ? F("8N2") : F("8E1"));
    } else if (c == 'b' || c == 'B') {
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
        gIllumination = (uint8_t)strtoul(hex, nullptr, 16);
        txIllumination(true);
        endRxLine();
        Serial.print(F("[ILLUM] set to 0x"));
        printHex8(gIllumination);
        Serial.println();
      }
    }
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}

  Serial3.begin(9600, SERIAL_8E1);

  gMmi = new Mmi(&Serial3, SERIAL_8E1, 32, (uint8_t)kButtonEntryCount, (uint8_t)kWheelEntryCount);

  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    gButtons[i] = gMmi->createButton(kButtons[i].id);
    gLights[i] = new MmiLight(kButtons[i].id, gMmi);
  }
  for (size_t i = 0; i < kWheelEntryCount; ++i) {
    gWheels[i] = gMmi->createWheel(kWheels[i].id);
  }

  Serial.println(F("MMI lib diag ready. Default: button/wheel events only."));
  printHelp();

  delay(300);
  txIllumination(true);
  delay(100);
  txHighlight();
  vstage(F("Boot: illum 60 FF + LED brightness 64 99 01 (enableKeys НЕ шлём: 70 12 глушит панель; e = прислать вручную)"));
}

void loop() {
  handleConsole();
  pollRx();
  ledSweepTick();

  // Отложенный NEXT: если за kNextPendingMs не пришёл release-образ другой
  // клавиши, значит нажата действительно клавиша NEXT.
  if (gNextPending && (uint32_t)(millis() - gNextPendingMs) >= kNextPendingMs) {
    gNextPending = false;
    fireUnitEventNow(0x10, true);
  }

  // Keep-alive: одиночный 0x30 каждые 200 мс (как в MMI_3G).
  // Без него панель замолкает и перестаёт слать события/кадры колёс.
  if (gKeepAlive && (int32_t)(millis() - gKaNextMs) >= 0) {
    Serial3.write((uint8_t)0x30);
    gKaNextMs = millis() + kKaIntervalMs;
    if (gVerbose && (uint32_t)(millis() - gKaLogMs) >= 1000) {
      gKaLogMs = millis();
      endRxLine();
      Serial.println(F("[TX -> PANEL ka] 30"));
    }
  }

  // Illum-пинг каждые 650 мс: главный "не засыпай" сигнал панели.
  if (gIllumPing && (int32_t)(millis() - gIllumNextMs) >= 0) {
    txIllumination();
  }

  // library button state machines
  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    MmiButton *btn = gButtons[i];
    if (!btn) continue;

    // Авто-отпуск, если панель не прислала release.
    if (gBtnDown[i] && (millis() - gBtnLastEventMs[i]) > kAutoReleaseMs) {
      gBtnDown[i] = false;
      btn->updateTrigger(kButtons[i].id, false);
    }

    btn->update();
    bool pressedNow = btn->isPressed() || btn->isHeld();
    if (pressedNow != gLastPressed[i]) {
      endRxLine();
      Serial.print(kButtons[i].name);
      Serial.println(pressedNow ? F(" pressed") : F(" released"));
      if (gLights[i]) {
        // Ставим LED в очередь: панель принимает 68 xx <id> не мгновенно после
        // события, поэтому первый кадр уходит с задержкой, дальше повторяем.
        gLedActive[i] = true;
        gLedOn[i] = pressedNow;
        gLedLogged[i] = false;
        gLedNextMs[i] = millis() + kLedDelayMs;
      }
      gLastPressed[i] = pressedNow;
    }
  }

  // LED-зеркало: шлём 68 01/00 <id> с повторами, пока кнопка "нажата"
  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    if (!gLedMirror || !gLedActive[i] || !gLights[i]) continue;
    if ((int32_t)(millis() - gLedNextMs[i]) < 0) continue;

    if (gLedOn[i]) {
      gMmi->setIllumination(gIllumination);
      gLights[i]->set(true);
      for (uint8_t n = 1; n < kTxRepeat; ++n) gMmi->setLight(kButtons[i].id, true);
      gLedNextMs[i] = millis() + kLedRefreshMs;
    } else {
      gLights[i]->set(false);
      for (uint8_t n = 1; n < kTxRepeat; ++n) gMmi->setLight(kButtons[i].id, false);
      gLedActive[i] = false;
    }

    if (gVerbose && !gLedLogged[i]) {
      gLedLogged[i] = true;
      endRxLine();
      Serial.print(F("[S68] setLight "));
      Serial.print(gLedOn[i] ? F("ON  ") : F("OFF "));
      Serial.print(F("id=0x"));
      printHex8(kButtons[i].id);
      Serial.print(' ');
      Serial.println(kButtons[i].name);
    }
  }

  // library wheel state machines
  for (size_t i = 0; i < kWheelEntryCount; ++i) {
    MmiWheel *wheel = gWheels[i];
    if (!wheel) continue;
    if (gWheelPending[i] != 0) {
      wheel->turn(kWheels[i].id, (int8_t)gWheelPending[i]);
      gWheelPending[i] = 0;
    }
    wheel->update();
    if (wheel->wasTurned()) {
      endRxLine();
      Serial.print(kWheels[i].name);
      Serial.print(' ');
      int8_t amount = wheel->getAmount();
      if (amount > 0) Serial.print('+');
      Serial.print((int)amount);
      Serial.print(F(" t="));
      Serial.print(millis());
      if (gWheelFrame[i]) {
        Serial.print(F(" ["));
        printHex8((uint8_t)(gWheelFrame[i] >> 8));
        Serial.print(' ');
        printHex8((uint8_t)(gWheelFrame[i] & 0xFF));
        Serial.print(']');
        gWheelFrame[i] = 0;
      }
      Serial.println();
    }
  }
}
