// Host-side LSM6DSO driver. Matches two quirks of the real library:
// initialize() always succeeds, and failed reads return numbers, never NaN.
#pragma once

#include "Arduino.h"
#include "SPI.h"

typedef enum
{
  IMU_SUCCESS,
  IMU_HW_ERROR
} status_t;

#define BASIC_SETTINGS 0x01
#define WHO_AM_I_REG 0x0F

class LSM6DSO
{
public:
  bool beginSPI(uint8_t cs, uint32_t speed = 10000000, SPIClass &spi = SPI);
  bool initialize(uint8_t settings);
  status_t readRegister(uint8_t *out, uint8_t address);
  float readFloatGyroX();
  float readFloatGyroY();
  float readFloatGyroZ();
  float readFloatAccelX();
  float readFloatAccelY();
  float readFloatAccelZ();
  float readTempF();
};
