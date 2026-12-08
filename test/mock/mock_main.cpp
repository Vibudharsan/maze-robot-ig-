// Links Robot.cpp on the host and runs setup + a few idle loops (smoke test).
#include <string.h>
#include "Arduino.h"
#include "EEPROM.h"
#include "Robot.h"
MockSerial Serial;
MockEEPROM EEPROM;
int mockSerialAvailable() { return 0; }
int mockSerialRead() { return -1; }
void mockSerialWrite(const char* s) { fputs(s, stdout); }
static unsigned long us;
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}
int digitalRead(uint8_t) { return HIGH; }  // button released, jumpers open
int analogRead(uint8_t) { return 512; }
void analogWrite(uint8_t, int) {}
unsigned long micros() { return us += 50; }
unsigned long millis() { return micros() / 1000; }
void delay(unsigned long ms) { us += ms * 1000; }
int main() {
  memset(EEPROM.mem, 0xFF, sizeof EEPROM.mem);
  robotSetup();
  for (int i = 0; i < 2000; i++) robotLoop();
  return 0;
}
