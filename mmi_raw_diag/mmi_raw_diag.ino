// Минимальная диагностика MMI 3G / E380
// Цель: увидеть сырой поток от панели и проверить базовый обмен по протоколу.
//
// Подключение (Arduino Mega/2560):
//   MMI TX  -> Serial3 RX3 (15)d:\Projects\Arduino\MMI_3G_min\init.cpp
//   MMI RX  -> Serial3 TX3 (14)  (через нужный уровень/инверсию, если требуется железом)
//   GND общий
//
// Важно из рабочего MMI_3G: TX панели инвертирован, на RX3 обычно нужен аппаратный инвертор.

const byte PKT_ENABLE_KEYS[] = {0x10, 0x02, 0x70, 0x12, 0x10, 0x03, 0xA7}; // enableKeys
const byte PKT_ILLUM_MAX[]   = {0x10, 0x02, 0x60, 0xFF, 0x10, 0x03, 0x84}; // illumination max

byte payload[32];
byte payloadLen = 0;
bool inFrame = false;
bool prevDle = false;
bool waitCrc = false;

byte burst[64];
byte burstLen = 0;
uint32_t lastRxMs = 0;
bool rxLineOpen = false;
uint32_t lastPanelSeenMs = 0;

void endRxLine() {
  if (rxLineOpen) {
    Serial.println();
    rxLineOpen = false;
  }
}

void printHexByte(uint8_t b) {
  if (b < 0x10) Serial.print('0');
  Serial.print(b, HEX);
  Serial.print(' ');
}

void printStage(const char *stage) {
  Serial.print("[STAGE] ");
  Serial.println(stage);
}

void sendPacket(const char *name, const byte *pkt, size_t len, const char *stage) {
  endRxLine();
  if (stage && stage[0]) printStage(stage);
  Serial.print("[TX -> PANEL ");
  Serial.print(name);
  Serial.print("] ");
  for (size_t i = 0; i < len; i++) printHexByte(pkt[i]);
  Serial.println();
  Serial3.write(pkt, len);
}

bool burstIsPanelAck() {
  return burstLen == 1 && burst[0] == 0x06;
}

bool burstIsPing(uint8_t &state) {
  // В рабочем MMI_3G пинг состояния распознавался как 67 1A <state> ...
  for (byte i = 0; i + 2 < burstLen; i++) {
    if (burst[i] == 0x67 && burst[i + 1] == 0x1A) {
      state = burst[i + 2];
      return true;
    }
  }
  return false;
}

void flushBurst() {
  if (burstLen == 0) return;
  endRxLine();

  uint8_t pingState = 0;
  bool panelAck = burstIsPanelAck();
  if (panelAck) {
    printStage("Panel -> Arduino: ACK 0x06 (panel confirmed our frame)");
  } else if (burstIsPing(pingState)) {
    Serial.print("[STAGE] Panel -> Arduino: ping/state 67 1A, state=0x");
    printHexByte(pingState);
    Serial.println("(known from MMI_3G sniff; not DLE protocol frame)");
  } else {
    printStage("Panel -> Arduino: raw burst received (not recognized as DLE frame)");
  }

  // Как в MMI_3G: отвечаем ACK 0x06 на не-ACK burst от панели.
  if (!panelAck) {
    bool longSilence = (lastPanelSeenMs == 0) || ((millis() - lastPanelSeenMs) > 5000);
    lastPanelSeenMs = millis();

    Serial3.write((byte)0x06);
    Serial.print("[TX -> PANEL ACK] 06");
    Serial.println(" (auto-ACK on burst, MMI_3G style)");

    // Если панель появилась после тишины/переподключения питания - повторяем init.
    if (longSilence) {
      printStage("Panel seen after silence: resend init (illum + enableKeys)");
      delay(30);
      sendPacket("illumMax", PKT_ILLUM_MAX, sizeof(PKT_ILLUM_MAX),
                 "Arduino -> Panel: resend illumination");
      delay(50);
      sendPacket("enableKeys", PKT_ENABLE_KEYS, sizeof(PKT_ENABLE_KEYS),
                 "Arduino -> Panel: resend enableKeys");
    }
  }

  burstLen = 0;
}

void onFrameEnd(uint8_t crc) {
  // ACK обязателен по протоколу после валидного кадра, чтобы панель не замолчала.
  Serial3.write((byte)0x06);
  endRxLine();
  printStage("Arduino -> Panel: ACK 0x06 for received DLE frame");
  Serial.print("[TX ACK] 06  ; crc=");
  printHexByte(crc);
  Serial.println();

  Serial.print("[RX FRAME] ");
  for (byte i = 0; i < payloadLen; i++) printHexByte(payload[i]);
  Serial.println();

  if (payloadLen > 0 && payload[0] == 0x79) {
    printStage("Panel -> Arduino: WAKEUP 0x79");
    sendPacket("enableKeys", PKT_ENABLE_KEYS, sizeof(PKT_ENABLE_KEYS),
               "Arduino -> Panel: send enableKeys after wakeup");
  } else if (payloadLen > 0 && payload[0] == 0x35) {
    printStage("Panel -> Arduino: KEYS ENABLED 0x35");
  } else if (payloadLen > 0) {
    printStage("Panel -> Arduino: DLE frame received");
  }

  payloadLen = 0;
  inFrame = false;
  waitCrc = false;
  prevDle = false;
  burstLen = 0;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}

  // MMI_3G использовал 9600 8E1 с аппаратным инвертором на RX.
  // На этом подключении 8N1 давал более узнаваемые пинги 67 1A ...; пробуем 8N1.
  Serial3.begin(9600, SERIAL_8N1);

  Serial.println();
  Serial.println("=== MMI raw diag ===");
  Serial.println("Port: Serial3 RX3=15 TX3=14, 9600 8N1");
  Serial.println("[RX] = raw bytes from panel, [TX -> PANEL ...] = bytes sent by Arduino");

  delay(300);

  // Минимальный старт: подсветка + активация клавиш. Без keep-alive спама.
  sendPacket("illumMax", PKT_ILLUM_MAX, sizeof(PKT_ILLUM_MAX),
             "Arduino -> Panel: boot, send illumination");
  delay(50);
  sendPacket("enableKeys", PKT_ENABLE_KEYS, sizeof(PKT_ENABLE_KEYS),
             "Arduino -> Panel: boot, send enableKeys");

  printStage("Waiting for panel response");
}

void loop() {
  while (Serial3.available()) {
    uint8_t b = Serial3.read();
    lastRxMs = millis();

    if (burstLen < sizeof(burst)) burst[burstLen++] = b;

    if (!rxLineOpen) {
      Serial.print("[RX <- PANEL] ");
      rxLineOpen = true;
    }
    printHexByte(b);

    if (waitCrc) {
      // b = CRC байт кадра на проводе
      onFrameEnd(b);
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
        payload[payloadLen++] = 0x10; // DLE stuffing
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

  // Конец burst: пауза > 120 мс, как в MMI_3G sniff.
  if (burstLen > 0 && (millis() - lastRxMs) > 120) {
    flushBurst();
  }
}
