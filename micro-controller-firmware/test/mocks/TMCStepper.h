// Host-side TMC5160Stepper. As in the real library, this object only holds
// shadow state; the registers live in sim::TmcChip and survive an ESP32 reset.
#pragma once

#include "Arduino.h"

class TMC5160Stepper
{
public:
  TMC5160Stepper(uint16_t cs, float) : cs_(cs) {}

  void begin();
  void toff(uint8_t value);
  void shaft(bool value);
  void RAMPMODE(uint8_t value);
  void VMAX(uint32_t value);
  void AMAX(uint16_t value);
  void XACTUAL(int32_t value);
  int32_t XACTUAL();
  void XTARGET(int32_t value);
  int32_t XTARGET();
  void X_ENC(int32_t value);
  int32_t X_ENC();
  void rms_current(uint16_t milliamps, float hold_multiplier);
  uint8_t GSTAT();
  void GSTAT(uint8_t); // The real library ignores the value and clears every flag.

  // Accepted but not modelled.
  void microsteps(uint16_t) {}
  void iholddelay(uint8_t) {}
  void en_pwm_mode(bool) {}
  void pwm_autoscale(bool) {}
  void blank_time(uint8_t) {}
  void TCOOLTHRS(uint32_t) {}
  void THIGH(uint32_t) {}
  void semin(uint8_t) {}
  void semax(uint8_t) {}
  void sedn(uint8_t) {}
  void VDCMIN(uint32_t) {}
  void pwm_freq(uint8_t) {}
  void pwm_grad(uint8_t) {}
  void pwm_ofs(uint8_t) {}
  void a1(uint16_t) {}
  void v1(uint32_t) {}
  void DMAX(uint16_t) {}
  void d1(uint16_t) {}
  void VSTOP(uint32_t) {}

private:
  uint16_t cs_;
};
