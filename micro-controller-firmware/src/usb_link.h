#ifndef USB_LINK_H
#define USB_LINK_H

#include <Arduino.h>
#include <USBCDC.h>

// USB serial port whose writes cannot block forever. When the send buffer stops
// draining, USBCDC::write() waits for as long as the host holds the port open,
// which freezes loop().
class UsbLink : public USBCDC
{
public:
  using USBCDC::write;
  size_t write(const uint8_t *buffer, size_t size) override;

  // True while the host holds the port open. USBCDC's own flag can stay false after
  // the port is reopened, because it also watches for the reboot sequence.
  bool hostConnected() const;

  // How long nothing could be sent to a connected host, in ms. 0 when sending works.
  uint32_t jammedMs();

private:
  bool jammed = false;
  uint32_t jammed_since = 0;
};

#endif
