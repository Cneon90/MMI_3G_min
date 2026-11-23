const byte PKT_ENABLE_KEYS[] = {0x10, 0x02, 0x70, 0x12, 0x10, 0x03, 0xA7};
const byte PKT_ILLUM_MAX[]   = {0x10, 0x02, 0x60, 0xFF, 0x10, 0x03, 0x84};

byte buf[32];
byte idx = 0;
bool inFrame = false;
bool prevDle = false;
bool waitCrc = false;

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600, SERIAL_8N1); // Если байты идут искажёнными, поменяйте на SERIAL_8E1
  delay(400);

  Serial1.write(PKT_ILLUM_MAX, sizeof(PKT_ILLUM_MAX));
  delay(50);
  Serial1.write(PKT_ENABLE_KEYS, sizeof(PKT_ENABLE_KEYS));
  Serial.println("Ready. Press keys...");
}

void loop() {
  while (Serial1.available()) {
    byte b = Serial1.read();

    if (waitCrc) {
      waitCrc = false;
      Serial1.write((byte)0x06); // Безусловный ACK, чтобы панель не зависала
      parseFrame();
      idx = 0;
      inFrame = false;
      continue;
    }

    if (prevDle) {
      prevDle = false;
      if (b == 0x02) { inFrame = true; idx = 0; continue; }
      if (b == 0x03 && inFrame) { waitCrc = true; continue; }
      if (b == 0x10 && inFrame && idx < sizeof(buf)) { buf[idx++] = 0x10; continue; }
    }

    if (b == 0x10) { prevDle = true; continue; }
    if (inFrame && idx < sizeof(buf)) { buf[idx++] = b; }
  }
}

void parseFrame() {
  if (idx == 0) return;

  if (buf[0] == 0x79) {
    Serial.println("Wakeup (0x79) -> send enableKeys");
    Serial1.write(PKT_ENABLE_KEYS, sizeof(PKT_ENABLE_KEYS));
  } else if (buf[0] == 0x35) {
    Serial.println("Keys ENABLED (0x35)!");
  } else if (buf[0] == 0x30 && idx > 1) {
    Serial.print("BTN DOWN: 0x"); Serial.println(buf[1], HEX);
  } else if (buf[0] == 0x31 && idx > 1) {
    Serial.print("BTN UP:   0x"); Serial.println(buf[1], HEX);
  } else if ((buf[0] == 0x40 || buf[0] == 0x41) && idx > 1) {
    Serial.print("VOL WHEEL: "); Serial.println(buf[0] == 0x40 ? +buf[1] : -buf[1]);
  } else if ((buf[0] == 0x50 || buf[0] == 0x51) && idx > 1) {
    Serial.print("MAIN WHEEL: "); Serial.println(buf[0] == 0x50 ? +buf[1] : -buf[1]);
  } else {
    Serial.print("RAW: ");
    for (byte i = 0; i < idx; i++) { Serial.print(buf[i], HEX); Serial.print(" "); }
    Serial.println();
  }
}
