// Host-side stand-in for the Arduino core, backed by a simulated clock and pins.
#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using std::abs;
using std::isinf;
using std::isnan;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

constexpr uint8_t OUTPUT = 0x03;
constexpr uint8_t LOW = 0x0;
constexpr uint8_t HIGH = 0x1;

unsigned long millis();
unsigned long micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin);
int analogRead(uint8_t pin);

struct EspClass
{
  uint32_t getFreeHeap() const { return 200000; }
  uint32_t getHeapSize() const { return 300000; }
  uint32_t getCpuFreqMHz() const { return 240; }
  [[noreturn]] void restart() const; // Throws sim::McuRestarted
};
extern const EspClass ESP;
