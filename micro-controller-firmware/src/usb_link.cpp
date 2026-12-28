#include "usb_link.h"

#include <tusb.h>

// Long enough for a busy host. The agent discards packets that were cut short.
#define USB_WRITE_TIMEOUT_MS 50

bool UsbLink::hostConnected() const
{
  return tud_cdc_n_connected(0);
}

size_t UsbLink::write(const uint8_t *buffer, size_t size)
{
  size_t sent = 0;
  uint32_t last_progress = millis();

  while (sent < size && hostConnected())
  {
    size_t space = (size_t)availableForWrite();
    if (space > 0)
    {
      // This much fits, so USBCDC::write() has nothing to wait for.
      size_t chunk = size - sent < space ? size - sent : space;
      size_t written = USBCDC::write(buffer + sent, chunk);
      if (written == 0)
      {
        break;
      }
      sent += written;
      last_progress = millis();
      jammed = false;
      continue;
    }

    flush();
    // Wait only once per jam, so that later writes do not slow down loop().
    if (jammed)
    {
      break;
    }
    if ((uint32_t)(millis() - last_progress) >= USB_WRITE_TIMEOUT_MS)
    {
      jammed = true;
      jammed_since = millis();
      break;
    }
    delay(1);
  }

  return sent;
}

uint32_t UsbLink::jammedMs()
{
  if (!hostConnected())
  {
    jammed = false;
  }
  return jammed ? (uint32_t)(millis() - jammed_since) : 0;
}
