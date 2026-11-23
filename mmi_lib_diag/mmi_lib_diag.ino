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
static uint32_t lastIllumMs = 0;
static bool panelSeen = false;
static bool rxLineOpen = false;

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
static void txAck() {
  Serial3.write((uint8_t)0x06);
  if (gVerbose) {
    endRxLine();
    Serial.println(F("[TX -> PANEL ACK] 06"));
  }
}

static void txIllumination() {
  if (gVerbose) {
    endRxLine();
    Serial.print(F("[TX -> PANEL illum] 60 "));
    printHex8(gIllumination);
    Serial.println();
  }
  gMmi->setIllumination(gIllumination);
  lastIllumMs = millis();
}

static void txEnableKeys() {
  if (gVerbose) {
    endRxLine();
    Serial.println(F("[TX -> PANEL enableKeys] 70 12"));
  }
  gMmi->enableKeys();
}

static void panelReady() {
  panelSeen = true;
  lastPanelSeenMs = millis();
  endRxLine();
  Serial.println(F("[PANEL] READY (0x35) - keys enabled"));
  txIllumination();
}

// ---------------- library state feeding ----------------
static void setButton(uint8_t id, bool pressed) {
  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    if (gButtons[i] && kButtons[i].id == id) {
      gButtons[i]->updateTrigger(id, pressed);
    }
  }
}

static void setWheel(uint8_t id, int8_t amount) {
  for (size_t i = 0; i < kWheelEntryCount; ++i) {
    if (gWheels[i] && kWheels[i].id == id) {
      gWheels[i]->turn(id, amount);
    }
  }
}

// ---------------- image events (67 3E/3A) ----------------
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

static void imgFireEvents(const uint8_t *buf, size_t len) {
  uint8_t comb[80];
  size_t n = 0;
  for (size_t k = 0; k < carryLen && n < sizeof(comb); ++k) comb[n++] = carry[k];
  for (size_t k = 0; k < len && n < sizeof(comb); ++k) comb[n++] = buf[k];

  for (size_t i = 0; i + 2 < n; ++i) {
    int id; bool pressed;
    if (!imgEvtDecode(comb, n, i, id, pressed)) continue;
    if (id == lastImgId && pressed == lastImgPressed && (millis() - lastImgMs) < 700) continue;
    lastImgId = id; lastImgPressed = pressed; lastImgMs = millis();

    setButton((uint8_t)id, pressed);
    if (gVerbose) {
      endRxLine();
      Serial.print(F("[BTN-IMG] "));
      Serial.print(pressed ? F("DOWN") : F("UP"));
      Serial.print(F(" id=0x"));
      printHex8((uint8_t)id);
      Serial.print(' ');
      Serial.println(btnName((uint8_t)id));
    }
    i += 2;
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

static void flushBurst() {
  if (burstLen == 0) return;
  if (gVerbose) endRxLine();

  bool panelAck = (burstLen == 1 && burst[0] == 0x06);
  bool allZero = true;
  for (uint8_t i = 0; i < burstLen; ++i) if (burst[i]) { allZero = false; break; }

  uint8_t pingState = 0xFF;
  for (uint8_t i = 0; i + 2 < burstLen; ++i) {
    if (burst[i] == 0x67 && burst[i + 1] == 0x1A) { pingState = burst[i + 2]; break; }
  }

  if (gVerbose) {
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
    txAck();

    if (firstContact) {
      vstage(F("Panel first contact: resend illum + enableKeys"));
      delay(30);
      txIllumination();
      delay(50);
      txEnableKeys();
    }
  }

  burstLen = 0;
}

static void pollRx() {
  while (Serial3.available()) {
    uint8_t b = Serial3.read();
    lastRxMs = millis();
    lastPanelRxMs = lastRxMs;

    if (burstLen < sizeof(burst)) burst[burstLen++] = b;

    if (gVerbose) {
      if (!rxLineOpen) {
        Serial.print(F("[RX <- PANEL] "));
        rxLineOpen = true;
      }
      printHex8(b);
      Serial.print(' ');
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

  if (burstLen > 0 && (millis() - lastRxMs) > 120) flushBurst();
}

// ---------------- console ----------------
static void printHelp() {
  Serial.println(F("Commands: v=verbose, bXX=illum hex (bFF), ?=help"));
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
        txIllumination();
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
  txIllumination();
  delay(50);
  txEnableKeys();
  vstage(F("Boot: illumination + enableKeys sent"));
}

void loop() {
  handleConsole();
  pollRx();

  // panel ping / keep illumination alive
  if (panelSeen && (millis() - lastIllumMs) > 650) {
    txIllumination();
  }

  // library button state machines
  for (size_t i = 0; i < kButtonEntryCount; ++i) {
    MmiButton *btn = gButtons[i];
    if (!btn) continue;
    btn->update();
    bool pressedNow = btn->isPressed() || btn->isHeld();
    if (pressedNow != gLastPressed[i]) {
      endRxLine();
      Serial.print(kButtons[i].name);
      Serial.println(pressedNow ? F(" pressed") : F(" released"));
      if (gLights[i]) gLights[i]->set(pressedNow);
      gLastPressed[i] = pressedNow;
    }
  }

  // library wheel state machines
  for (size_t i = 0; i < kWheelEntryCount; ++i) {
    MmiWheel *wheel = gWheels[i];
    if (!wheel) continue;
    wheel->update();
    if (wheel->wasTurned()) {
      endRxLine();
      Serial.print(kWheels[i].name);
      Serial.print(' ');
      int8_t amount = wheel->getAmount();
      if (amount > 0) Serial.print('+');
      Serial.println((int)amount);
    }
  }
}
