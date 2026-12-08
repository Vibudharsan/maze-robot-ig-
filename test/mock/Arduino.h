// Minimal host mock of the Arduino core: enough to compile and link Robot.cpp with g++.
// Not a simulator: sensors read mid-scale, time advances on every micros()/millis() call.
#ifndef MOCK_ARDUINO_H
#define MOCK_ARDUINO_H
#include <stdint.h>
#include <stdio.h>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define DEC 10
#define HEX 16
#define A0 14

class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))

void pinMode(uint8_t, uint8_t);
void digitalWrite(uint8_t, uint8_t);
int digitalRead(uint8_t);
int analogRead(uint8_t);
void analogWrite(uint8_t, int);
unsigned long millis();
unsigned long micros();
void delay(unsigned long);

// Serial is routed through hooks so a host test can feed commands and capture output.
int mockSerialAvailable();
int mockSerialRead();
void mockSerialWrite(const char* s);

class MockSerial {
 public:
  void begin(unsigned long) {}
  int available() { return mockSerialAvailable(); }
  int read() { return mockSerialRead(); }
  int availableForWrite() { return 63; }
  void print(const __FlashStringHelper* s) { mockSerialWrite(reinterpret_cast<const char*>(s)); }
  void print(const char* s) { mockSerialWrite(s); }
  void print(char c) { const char b[2] = {c, 0}; mockSerialWrite(b); }
  void print(unsigned char v, int b = DEC) { print((unsigned long)v, b); }
  void print(int v, int b = DEC) { print((long)v, b); }
  void print(unsigned int v, int b = DEC) { print((unsigned long)v, b); }
  void print(long v, int b = DEC) { char t[24]; snprintf(t, sizeof t, b == HEX ? "%lX" : "%ld", v); mockSerialWrite(t); }
  void print(unsigned long v, int b = DEC) { char t[24]; snprintf(t, sizeof t, b == HEX ? "%lX" : "%lu", v); mockSerialWrite(t); }
  template <typename T> void println(T v) { print(v); mockSerialWrite("\n"); }
  template <typename T> void println(T v, int b) { print(v, b); mockSerialWrite("\n"); }
  void println() { mockSerialWrite("\n"); }
};
extern MockSerial Serial;
#endif
