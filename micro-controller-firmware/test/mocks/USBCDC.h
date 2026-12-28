#pragma once

struct USBCDC
{
  void begin(unsigned long) const
  {
    // The simulated host is always connected.
  }
  explicit operator bool() const { return true; }
};
