// Готовые пакеты с уже посчитанной CRC (как в arduinoMmi.h)
const byte PKT_ENABLE_KEYS[] = {0x10, 0x02, 0x70, 0x12, 0x10, 0x03, 0xA7};
const byte PKT_ILLUM_MAX[]   = {0x10, 0x02, 0x60, 0xFF, 0x10, 0x03, 0x84};

unsigned long lastKeepAlive = 0;
bool prevWasDle = false;
bool waitCrc = false;

void setup() {
  Serial.begin(115200);
  // Сначала проверьте SERIAL_8E1 (стандарт для VAG E380), затем SERIAL_8N1
  Serial1.begin(9600, SERIAL_8E1); 
  
  delay(300);
  Serial1.write(PKT_ILLUM_MAX, sizeof(PKT_ILLUM_MAX));
  delay(50);
  Serial1.write(PKT_ENABLE_KEYS, sizeof(PKT_ENABLE_KEYS));
  Serial.println("Start test (bez proverki CRC)...");
}

void loop() {
  while (Serial1.available()) {
    byte b = Serial1.read();
    if (b < 0x10) Serial.print("0");
    Serial.print(b, HEX);
    Serial.print(" ");

    // Если предыдущий байт был 0x03 (конец пакета), текущий байт b — это CRC
    if (waitCrc) {
      waitCrc = false;
      Serial.println(" -> send ACK (06)");
      Serial1.write((byte)0x06); // Безусловно подтверждаем приём!
      continue;
    }

    if (prevWasDle && b == 0x03) {
      waitCrc = true; // Следующий байт будет контрольной суммой
    }
    prevWasDle = (b == 0x10 && !prevWasDle);
  }

  // Раз в 1.5 секунды поддерживаем активность панели
  if (millis() - lastKeepAlive > 1500) {
    lastKeepAlive = millis();
    Serial1.write(PKT_ENABLE_KEYS, sizeof(PKT_ENABLE_KEYS));
  }
}