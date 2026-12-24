#pragma once

struct ESPUSB
{
  bool begin() const { return true; }
};
extern const ESPUSB USB;
