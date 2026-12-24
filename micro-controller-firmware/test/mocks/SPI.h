#pragma once

#include <cstdint>

struct SPIClass
{
  void begin() const
  {
    // The simulated bus needs no setup.
  }
  void setFrequency(uint32_t) const
  {
    // Bus timing is not modelled.
  }
};
extern const SPIClass SPI;
