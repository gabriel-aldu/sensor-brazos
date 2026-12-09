// URM37 serial diagnostic (built only in the "diag" environment).
// Talks to the sensor over its TTL serial port to check it is alive,
// read its stored mode, and take a distance reading without PWM.
//
// Wiring (in addition to VCC/GND):
//   Sensor TXD -> Arduino D0 (RX1)
//   Sensor RXD -> Arduino D1 (TX1)
//
// Serial monitor at 9600. Send 'p' to store passive (trigger) mode.
#ifdef URM37_DIAG
#include <Arduino.h>

// Sends a 4-byte command (cmd, d0, d1, checksum) and reads the 4-byte reply.
bool urmCommand(uint8_t cmd, uint8_t d0, uint8_t d1, uint8_t reply[4])
{
  while (Serial1.available()) Serial1.read();
  uint8_t frame[4] = {cmd, d0, d1, (uint8_t)(cmd + d0 + d1)};
  Serial1.write(frame, 4);

  unsigned long start = millis();
  int n = 0;
  while (n < 4 && millis() - start < 500)
  {
    if (Serial1.available()) reply[n++] = Serial1.read();
  }
  if (n < 4) return false;
  return reply[0] == cmd && (uint8_t)(reply[0] + reply[1] + reply[2]) == reply[3];
}

void printReply(const char *label, bool ok, uint8_t r[4])
{
  Serial.print(label);
  if (!ok) { Serial.println("no valid reply"); return; }
  for (int i = 0; i < 4; i++) { Serial.print("0x"); Serial.print(r[i], HEX); Serial.print(' '); }
  Serial.println();
}

void setup()
{
  Serial.begin(9600);
  Serial1.begin(9600);
  while (!Serial && millis() < 3000) {}
  delay(500);
}

void loop()
{
  uint8_t r[4];

  bool ok = urmCommand(0x11, 0x00, 0x00, r);           // temperature
  printReply("Temperature: ", ok, r);

  ok = urmCommand(0x33, 0x02, 0x00, r);                // read EEPROM mode byte
  printReply("Mode byte:   ", ok, r);
  if (ok)
  {
    if (r[2] == 0xAA) Serial.println("  -> AUTO mode (trigger ignored). Send 'p' to fix.");
    else if (r[2] == 0xBB) Serial.println("  -> PASSIVE mode (trigger should work)");
  }

  ok = urmCommand(0x22, 0x00, 0x00, r);                // serial distance reading
  printReply("Distance:    ", ok, r);
  if (ok)
  {
    unsigned int cm = (r[1] << 8) | r[2];
    Serial.print("  -> ");
    if (cm == 0xFFFF) Serial.println("invalid");
    else { Serial.print(cm); Serial.println(" cm"); }
  }

  if (Serial.available() && Serial.read() == 'p')
  {
    ok = urmCommand(0x44, 0x02, 0xBB, r);              // write passive mode
    printReply("Set passive: ", ok, r);
  }

  Serial.println();
  delay(1000);
}

#endif
