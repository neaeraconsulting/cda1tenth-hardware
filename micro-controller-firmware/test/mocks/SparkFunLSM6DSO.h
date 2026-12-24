// Host-side LSM6DSO driver. Matches two quirks of the real library:
// initialize() always succeeds, and failed reads return numbers, never NaN.
#pragma once

#include "Arduino.h"
#include "SPI.h"

using status_t = int;
constexpr status_t IMU_SUCCESS = 0;

constexpr uint8_t BASIC_SETTINGS = 0x01;
constexpr uint8_t WHO_AM_I_REG = 0x0F;

class LSM6DSO
{
public:
  bool beginSPI(uint8_t cs, uint32_t speed = 10000000, const SPIClass &spi = SPI) const;
  bool initialize(uint8_t settings) const;
  status_t readRegister(uint8_t *out, uint8_t address) const;
  float readFloatGyroX() const;
  float readFloatGyroY() const;
  float readFloatGyroZ() const;
  float readFloatAccelX() const;
  float readFloatAccelY() const;
  float readFloatAccelZ() const;
  float readTempF() const;
};
