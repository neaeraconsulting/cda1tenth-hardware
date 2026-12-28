// Light strip that shows its pixels in sim::shownPixels(pin).
#pragma once

#include <array>
#include <cstdint>

constexpr uint16_t NEO_GRB = 0;
constexpr uint32_t NEO_KHZ800 = 0;

class Adafruit_NeoPixel
{
public:
  Adafruit_NeoPixel(uint16_t, int16_t pin, uint32_t) : pin_(pin) {}
  void begin() const
  {
    // Nothing to set up in the simulation.
  }
  void clear() { pixels_.fill(0); }
  void setPixelColor(uint16_t index, uint32_t color) { pixels_.at(index) = color; }
  void show() const;
  static uint32_t Color(uint8_t red, uint8_t green, uint8_t blue)
  {
    return ((uint32_t)red << 16) | ((uint32_t)green << 8) | blue;
  }

private:
  int16_t pin_;
  std::array<uint32_t, 7> pixels_{};
};
