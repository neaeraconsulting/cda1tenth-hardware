#pragma once

#include <cstdint>

// Whether the host holds the serial port open (DTR).
bool tud_cdc_n_connected(uint8_t itf);
