#pragma once

struct USBCDC
{
  void begin(unsigned long) {}
  explicit operator bool() const { return true; }
};
