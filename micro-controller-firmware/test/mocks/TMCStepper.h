// Host-side TMC5160Stepper. As in the real library, this object only holds
// shadow state; the registers live in sim::TmcChip and survive an ESP32 reset.
#pragma once

#include "Arduino.h"

class TMC5160Stepper
{
public:
  TMC5160Stepper(uint16_t cs, float) : cs_(cs) {}

  void begin() const;
  void toff(uint8_t value) const;
  void shaft(bool value) const;
  void RAMPMODE(uint8_t value) const;
  void VMAX(uint32_t value) const;
  void AMAX(uint16_t value) const;
  void XACTUAL(int32_t value) const;
  int32_t XACTUAL() const;
  void XTARGET(int32_t value) const;
  int32_t XTARGET() const;
  void X_ENC(int32_t value) const;
  int32_t X_ENC() const;
  void rms_current(uint16_t milliamps, float hold_multiplier) const;
  uint8_t GSTAT() const;
  void GSTAT(uint8_t) const; // The real library ignores the value and clears every flag.

  // Accepted but not modelled.
  void microsteps(uint16_t) const { /* Not modelled */ }
  void iholddelay(uint8_t) const { /* Not modelled */ }
  void en_pwm_mode(bool) const { /* Not modelled */ }
  void pwm_autoscale(bool) const { /* Not modelled */ }
  void blank_time(uint8_t) const { /* Not modelled */ }
  void TCOOLTHRS(uint32_t) const { /* Not modelled */ }
  void THIGH(uint32_t) const { /* Not modelled */ }
  void semin(uint8_t) const { /* Not modelled */ }
  void semax(uint8_t) const { /* Not modelled */ }
  void sedn(uint8_t) const { /* Not modelled */ }
  void VDCMIN(uint32_t) const { /* Not modelled */ }
  void pwm_freq(uint8_t) const { /* Not modelled */ }
  void pwm_grad(uint8_t) const { /* Not modelled */ }
  void pwm_ofs(uint8_t) const { /* Not modelled */ }
  void a1(uint16_t) const { /* Not modelled */ }
  void v1(uint32_t) const { /* Not modelled */ }
  void DMAX(uint16_t) const { /* Not modelled */ }
  void d1(uint16_t) const { /* Not modelled */ }
  void VSTOP(uint32_t) const { /* Not modelled */ }

private:
  uint16_t cs_;
};
