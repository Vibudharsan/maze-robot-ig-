// Host mock of the AVR EEPROM library (RAM-backed; 2 KB because x86 pads the structs).
#ifndef MOCK_EEPROM_H
#define MOCK_EEPROM_H
#include <stdint.h>
struct MockEEPROM {
  uint8_t mem[2048];
  uint8_t read(int a) { return mem[a]; }
  void write(int a, uint8_t v) { mem[a] = v; }
  void update(int a, uint8_t v) { mem[a] = v; }
};
extern MockEEPROM EEPROM;
inline bool eeprom_is_ready() { return true; }
#endif
