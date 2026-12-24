#pragma once

#include <cstdint>

struct SPIClass
{
  void begin() {}
  void setFrequency(uint32_t) {}
};
extern SPIClass SPI;
