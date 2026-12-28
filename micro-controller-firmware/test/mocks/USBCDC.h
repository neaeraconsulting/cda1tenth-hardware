#pragma once

#include <cstddef>
#include <cstdint>

class Stream
{
public:
  virtual ~Stream() = default;
  virtual size_t write(const uint8_t *buffer, size_t size) = 0;
};

// Behaves like the ESP32 core: write() waits for free space with no time limit
// as long as the host holds the port open.
class USBCDC : public Stream
{
public:
  void begin(unsigned long) const
  {
    // sim::usb() decides whether the host is connected.
  }
  explicit operator bool() const;
  int availableForWrite() const;
  void flush() const
  {
    // The simulated buffer sends itself unless sim::usb().jammed is set.
  }
  size_t write(const uint8_t *buffer, size_t size) override;
};
