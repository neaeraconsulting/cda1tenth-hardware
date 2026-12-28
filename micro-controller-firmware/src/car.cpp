#include "car.h"
#include <limits.h>
#include <math.h>

SteeringMotor::SteeringMotor(int cs) : driver(cs, R_SENSE), cs_pin(cs) {}

void SteeringMotor::begin()
{
  pinMode(cs_pin, OUTPUT);
  digitalWrite(cs_pin, HIGH);

  driver.begin();
  driver.microsteps(MICROSTEPS);
  driver.RAMPMODE(0);

  driver.rms_current(STEERING_RUN_CURRENT_MA, STEERING_HOLD_MULTIPLIER);
  driver.iholddelay(5);

  driver.en_pwm_mode(true);
  driver.pwm_autoscale(true);
  driver.toff(4);
  driver.blank_time(24);
  driver.TCOOLTHRS(0xFFFFF);
  driver.THIGH(0);
  driver.semin(5);
  driver.semax(2);
  driver.sedn(0b01);
  driver.VDCMIN(0);

  driver.pwm_freq(1);
  driver.pwm_grad(1);
  driver.pwm_ofs(247);

  driver.a1(1000);
  driver.v1(1000);
  driver.AMAX(2000);
  driver.DMAX(2000);
  driver.VMAX(3000);
  driver.d1(1000);
  driver.VSTOP(10);

  driver.GSTAT(GSTAT_RESET | GSTAT_DRIVER_ERROR | GSTAT_CHARGE_PUMP);
  motorEnabled = true;
  lastCorrectionMicros = micros();
}

float SteeringMotor::normalizeAngle(float angle) const
{
  while (angle > 180.0f)
    angle -= DEGREES_PER_REVOLUTION;
  while (angle < -180.0f)
    angle += DEGREES_PER_REVOLUTION;
  return angle;
}

float SteeringMotor::getSteeringAngle() const
{
  int samples[5];
  for (int i = 0; i < 5; i++)
    samples[i] = analogRead(STEERING_SENSOR_PIN);

  for (int i = 1; i < 5; i++)
  {
    int value = samples[i];
    int j = i - 1;
    while (j >= 0 && samples[j] > value)
    {
      samples[j + 1] = samples[j];
      j--;
    }
    samples[j + 1] = value;
  }

  int raw = samples[2];
  float angle = ((float)raw / STEERING_SENSOR_MAX_VALUE) * DEGREES_PER_REVOLUTION;
  return angle;
}

void SteeringMotor::setTargetAngle(float angle)
{
  float newTargetAngle = normalizeAngle(-angle);
  if (fabsf(newTargetAngle - targetAngle) < 0.1f)
  {
    return;
  }

  targetAngle = newTargetAngle;

  float stepsPerRev = MOTOR_STEPS * MICROSTEPS;
  float currentAngle = normalizeAngle(getSteeringAngle() - angleOffset);
  float currentSteps = (currentAngle / DEGREES_PER_REVOLUTION) * stepsPerRev * STEERING_GEAR_RATIO;

  driver.XACTUAL((int32_t)currentSteps);
}

void SteeringMotor::setCarSpeed(float speed)
{
  carSpeed = speed;
}

void SteeringMotor::enableMotor(bool enable)
{
  motorEnabled = enable;
  driver.toff(enable ? 4 : 0);
}

void SteeringMotor::setEncoderOffset(float offset)
{
  if (offset == angleOffset)
  {
    return;
  }

  angleOffset = offset;
  // The driver's position was measured from the old center.
  syncDriverPosition();
}

// Tell the driver where the wheels really are, without moving them. Targets are
// computed from the encoder, so a stale driver position turns into a wrong move.
void SteeringMotor::syncDriverPosition()
{
  float currentAngle = normalizeAngle(getSteeringAngle() - angleOffset);
  int32_t currentSteps = (int32_t)((currentAngle / DEGREES_PER_REVOLUTION) * MOTOR_STEPS * MICROSTEPS * STEERING_GEAR_RATIO);
  driver.XACTUAL(currentSteps);
  driver.XTARGET(currentSteps);
}

void SteeringMotor::updatePosition()
{
  uint32_t now = micros();

  bool shouldEnable = fabsf(carSpeed) > 0.1f;
  if (shouldEnable != motorEnabled)
  {
    if (shouldEnable)
    {
      // The wheels may have moved while the output was off.
      syncDriverPosition();
    }
    enableMotor(shouldEnable);
  }

  if (!motorEnabled)
  {
    correctionActive = false;
    return;
  }

  float currentAngle = normalizeAngle(getSteeringAngle() - angleOffset);
  float error = normalizeAngle(targetAngle - currentAngle);
  float absoluteError = fabsf(error);

  if (fabsf(currentAngle - lastExternalAngle) < SMALL_MOVEMENT_THRESHOLD)
  {
    stallCounter++;
  }
  else
  {
    stallCounter = 0;
  }
  lastExternalAngle = currentAngle;

  float stepsPerRev = MOTOR_STEPS * MICROSTEPS;
  int32_t currentSteps = (int32_t)((currentAngle / 360.0f) * stepsPerRev * STEERING_GEAR_RATIO);

  if (stallCounter > STALL_DETECTION_COUNT)
  {
    driver.XACTUAL(currentSteps);
    stallCounter = 0;
  }

  if (correctionActive)
  {
    correctionActive = absoluteError > STEERING_CORRECTION_STOP_ERROR_DEG;
  }
  else
  {
    correctionActive = absoluteError > STEERING_CORRECTION_START_ERROR_DEG;
  }

  if (correctionActive && fabsf(carSpeed) > 0.1f)
  {
    float maxCorrectionSteps = 200.0f;
    int32_t correctionSteps = (int32_t)(error * stepsPerRev * STEERING_GEAR_RATIO / 360.0f);

    if (correctionSteps > maxCorrectionSteps)
      correctionSteps = maxCorrectionSteps;
    else if (correctionSteps < -maxCorrectionSteps)
      correctionSteps = -maxCorrectionSteps;

    int32_t newTargetSteps = currentSteps + correctionSteps;
    driver.XTARGET(newTargetSteps);
  }
  else
  {
    // Preserve the last correction target inside the hysteresis band.
  }
}

// Any fault returned here means the car must stop.
DriverFault SteeringMotor::handleDriverFault()
{
  uint8_t status = driver.GSTAT();
  if (status & GSTAT_UNUSED_BITS)
  {
    return DriverFault::NONE; // Not a real reply; the driver has no power
  }
  if (status & GSTAT_RESET)
  {
    // The driver lost power, and with it all of its settings.
    begin();
    return DriverFault::POWER_LOST;
  }
  // The steering output is already off whenever the car is stopped.
  return (status & GSTAT_DRIVER_ERROR) ? DriverFault::ERROR : DriverFault::NONE;
}

DriveMotor::DriveMotor(int cs) : driver(cs, R_SENSE), cs_pin(cs) {}

void DriveMotor::begin()
{
  pinMode(cs_pin, OUTPUT);

  driver.begin();
  // The driver may still be running at the speed set before an ESP32 reset.
  driver.VMAX(0);
  driver.microsteps(MICROSTEPS);
  driver.RAMPMODE(DRIVE_RAMPMODE_POSITIVE_RPM);
  driver.shaft(false);
  driver.X_ENC(0);

  driver.rms_current(DRIVE_RUN_CURRENT_MA, DRIVE_HOLD_MULTIPLIER);
  driver.iholddelay(5);

  driver.en_pwm_mode(true);
  driver.pwm_autoscale(true);
  driver.toff(4);
  driver.blank_time(24);
  driver.TCOOLTHRS(0xFFFFF);
  driver.THIGH(0);
  driver.semin(5);
  driver.semax(2);
  driver.sedn(0b01);
  driver.VDCMIN(0);

  driver.pwm_freq(1);
  driver.pwm_grad(1);
  driver.pwm_ofs(247);

  driver.a1(1000);
  driver.v1(1000);
  driver.AMAX(1000);
  driver.DMAX(1000);
  driver.d1(1000);
  driver.VSTOP(10);

  last_time = micros();
  last_enc = driver.X_ENC();
  current_rpm = 0.0f;
  step_rate_cmd = 0.0f;
  driver.GSTAT(GSTAT_RESET | GSTAT_DRIVER_ERROR | GSTAT_CHARGE_PUMP);
}

void resetDriver(TMC5160Stepper &drv, int ENN_PIN)
{
  // Shared by all drivers, and may be held high on purpose
  int previous_level = digitalRead(ENN_PIN);
  digitalWrite(ENN_PIN, HIGH);
  delayMicroseconds(100);
  drv.GSTAT(0b111);
  digitalWrite(ENN_PIN, previous_level);
}

// Any fault returned here means the car must stop.
DriverFault DriveMotor::handleDriverFault()
{
  uint8_t status = driver.GSTAT();
  if (status & GSTAT_UNUSED_BITS)
  {
    return DriverFault::NONE; // Not a real reply; the driver has no power
  }
  if (status & GSTAT_RESET)
  {
    // The driver lost power, and with it all of its settings.
    begin();
    return DriverFault::POWER_LOST;
  }
  if (status & GSTAT_DRIVER_ERROR)
  {
    // Overheated or shorted: keep the output off until Car::clearDriverFaults().
    driver.toff(0);
    return DriverFault::ERROR;
  }
  if (status & GSTAT_CHARGE_PUMP)
  {
    resetDriver(driver, EN_PIN);
  }
  return DriverFault::NONE;
}

void DriveMotor::setSpeed(float rpm)
{
  target_steps_per_sec = (abs(rpm) / 60.0f) * MOTOR_STEPS * MICROSTEPS;
  target_rpm = rpm;
}

void DriveMotor::updateControlLoop()
{
  uint32_t now = micros();
  uint32_t dt = now - last_time;

  // One encoder tick is a large speed error over a short time, so measure over a
  // fixed minimum interval no matter how often this runs.
  if (dt >= ENCODER_SAMPLE_INTERVAL_US)
  {
    int32_t current_enc = driver.X_ENC();
    int32_t delta_enc = current_enc - last_enc;
    last_enc = current_enc;
    last_time = now;

    float measured_ticks_per_sec = (float)delta_enc * 1e6f / dt;
    float measured_steps_per_sec = measured_ticks_per_sec * ((float)(MOTOR_STEPS * MICROSTEPS) / (float)ENCODER_TICKS_PER_REVOLUTION);
    current_rpm = (measured_steps_per_sec / (float)(MOTOR_STEPS * MICROSTEPS)) * 60.0f;

    if (target_rpm < 0.0f && current_rpm > 0.0f)
    {
      current_rpm = -current_rpm;
    }

    // The count jumps when the driver loses power.
    if (fabsf(current_rpm) > MAX_PLAUSIBLE_RPM)
    {
      current_rpm = 0.0f;
    }
  }

  // Reverse with the ramp mode, not the shaft bit: the driver then ramps through
  // zero instead of flipping direction at speed. A stop keeps the direction, so
  // the motor slows down the way it was already turning.
  bool reverse = (target_steps_per_sec == 0) ? reverse_cmd : (target_rpm < 0.0f);
  if (step_rate_cmd != target_steps_per_sec || reverse_cmd != reverse)
  {
    step_rate_cmd = target_steps_per_sec;
    reverse_cmd = reverse;

    driver.RAMPMODE(reverse ? DRIVE_RAMPMODE_NEGATIVE_RPM : DRIVE_RAMPMODE_POSITIVE_RPM);
    driver.VMAX(step_rate_cmd);
  }
}

float DriveMotor::getCurrentRPM() const
{
  return current_rpm;
}

Car::Car(int rightCS, int leftCS, int steerCS)
    : rightMotor(rightCS), leftMotor(leftCS), steeringMotor(steerCS)
{
}

void Car::applyMotorSpeeds()
{
  // The turning center depends only on the steering angle, so the outer wheel is
  // the same one driving forward and in reverse.
  const float steeringAngleRad = steeringAngle * (M_PI / 180.0f);
  constexpr float minTurnAngle = 0.01f;

  if (fabsf(steeringAngleRad) < minTurnAngle)
  {
    rightMotor.setSpeed(speed);
    leftMotor.setSpeed(-speed);
  }
  else
  {
    float turning_radius = wheelbase / tanf(fabsf(steeringAngleRad));
    float inner_radius = turning_radius - (trackWidth / 2.0f);
    float outer_radius = turning_radius + (trackWidth / 2.0f);
    float speed_ratio = inner_radius / outer_radius;

    if (steeringAngleRad > 0)
    {
      rightMotor.setSpeed(speed);
      leftMotor.setSpeed(-speed * speed_ratio);
    }
    else
    {
      rightMotor.setSpeed(speed * speed_ratio);
      leftMotor.setSpeed(-speed);
    }
  }
}

bool Car::isDriverHealthy()
{
  return (millis() - last_motor_update_) < 1000;
}

void Car::emergencyStop()
{
  speed = 0.0f;
  steeringAngle = 0.0f;
  rightMotor.setSpeed(0.0f);
  leftMotor.setSpeed(0.0f);
  steeringMotor.setTargetAngle(0.0f);
  last_motor_update_ = millis();
}

// Called with a stop command only, so the car never starts moving by itself when
// a fault goes away, for example when an E-stop is released.
void Car::clearDriverFaults()
{
  if (driver_healthy_ || (uint32_t)(millis() - driver_error_time_) < driver_holdoff_ms_)
  {
    return;
  }

  rightMotor.begin();
  leftMotor.begin();
  steeringMotor.begin();
  driver_healthy_ = true;
  driver_holdoff_ms_ = 0;
}

void Car::updateControlLoops()
{
  const DriverFault faults[] = {rightMotor.handleDriverFault(), leftMotor.handleDriverFault(),
                                steeringMotor.handleDriverFault()};
  for (DriverFault fault : faults)
  {
    if (fault == DriverFault::NONE)
    {
      continue;
    }
    // An error stays reported until it is cleared, so time it from the start.
    if (fault == DriverFault::ERROR && driver_holdoff_ms_ == 0)
    {
      driver_error_time_ = millis();
      driver_holdoff_ms_ = DRIVER_FAULT_HOLDOFF_MS;
    }
    driver_healthy_ = false;
    // Not setSpeed(): that would count as the stop command that clears the fault.
    speed = 0.0f;
    steeringMotor.setCarSpeed(speed);
    applyMotorSpeeds();
  }

  rightMotor.updateControlLoop();
  leftMotor.updateControlLoop();
  steeringMotor.updatePosition();
}

void Car::begin()
{
  // Keep the motors released until every driver is configured and stopped.
  digitalWrite(EN_PIN, HIGH);
  pinMode(EN_PIN, OUTPUT);

  rightMotor.begin();
  delay(100);
  leftMotor.begin();
  delay(100);
  steeringMotor.begin();
  delay(100);

  digitalWrite(EN_PIN, LOW);
}

void Car::setSteeringAngle(float angle)
{
  steeringAngle = angle;
  steeringMotor.setTargetAngle(angle);
  last_steering_update_ = millis();
}

void Car::setSpeed(float rpm, float wheelbase, float trackWidth)
{
  this->wheelbase = wheelbase;
  this->trackWidth = trackWidth;
  if (rpm == 0.0f)
  {
    clearDriverFaults();
  }
  speed = driver_healthy_ ? rpm : 0.0f;

  steeringMotor.setCarSpeed(speed);
  applyMotorSpeeds();
  last_motor_update_ = millis();
}

float Car::getRightMotorRPM() const
{
  return rightMotor.getCurrentRPM();
}

float Car::getLeftMotorRPM() const
{
  return -leftMotor.getCurrentRPM();
}

float Car::getActualSteeringAngle() const
{
  float rawAngle = steeringMotor.getSteeringAngle();
  float actualAngle = steeringMotor.normalizeAngle(rawAngle - steeringMotor.angleOffset);
  return actualAngle;
}
