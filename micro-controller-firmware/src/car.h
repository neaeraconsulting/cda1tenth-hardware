#ifndef CAR_H
#define CAR_H

#include <Arduino.h>
#include <TMCStepper.h>
#include <SPI.h>
#include <limits.h>

// SPI pin definitions
#define CS_STEER 41
#define CS_RIGHT 39
#define CS_LEFT 40
#define MOSI_PIN 11
#define MISO_PIN 13
#define SCK_PIN 12
#define EN_PIN 4

// Stepper and driver parameters
#define R_SENSE 0.075f
#define MOTOR_STEPS 200
#define MICROSTEPS 16

#define STEERING_RUN_CURRENT_MA 350
#define STEERING_HOLD_MULTIPLIER 0.20f
#define DRIVE_RUN_CURRENT_MA 800
#define DRIVE_HOLD_MULTIPLIER 0.30f

// TMC5160 velocity modes: 1 runs in the positive direction, 2 in the negative.
// Positive wheel RPM is the motor's negative direction on this car.
#define DRIVE_RAMPMODE_POSITIVE_RPM 2
#define DRIVE_RAMPMODE_NEGATIVE_RPM 1

// Steering sensor parameters
#define STEERING_SENSOR_PIN 18
#define STEERING_SENSOR_MAX_VALUE 4095.0f
#define DEGREES_PER_REVOLUTION 360.0f

// Steering control parameters
#define STEERING_CORRECTION_INTERVAL 10000
#define STEERING_GEAR_RATIO (55.0f / 12.0f)
#define STEERING_CORRECTION_START_ERROR_DEG 1.5f
#define STEERING_CORRECTION_STOP_ERROR_DEG 1.0f
#define STALL_DETECTION_COUNT 8
#define SMALL_MOVEMENT_THRESHOLD 0.2f

// Wheel speed measurement
#define ENCODER_SAMPLE_INTERVAL_US 20000
#define MAX_PLAUSIBLE_RPM 2000.0f

// TMC5160 GSTAT flags
#define GSTAT_RESET 0x01
#define GSTAT_DRIVER_ERROR 0x02
#define GSTAT_CHARGE_PUMP 0x04
#define GSTAT_UNUSED_BITS 0xF8

// Wait at least this long before re-enabling a driver that reported an error
#define DRIVER_FAULT_HOLDOFF_MS 1000

enum class DriverFault
{
  NONE,
  POWER_LOST, // The driver restarted and has been configured again
  ERROR       // Overheated or shorted
};

class SteeringMotor
{
public:
  TMC5160Stepper driver;
  int cs_pin;
  float angleOffset = 187.5f;
  float targetAngle = 0.0f;
  uint32_t lastCorrectionMicros = 0;
  float lastExternalAngle = 0.0f;
  int stallCounter = 0;
  float carSpeed = 0.0f;
  bool motorEnabled = true;
  bool correctionActive = false;

  SteeringMotor(int cs);
  void begin();
  void setTargetAngle(float angle);
  void setCarSpeed(float speed);
  void enableMotor(bool enable);
  void setEncoderOffset(float offset);
  float getSteeringAngle() const;
  void syncDriverPosition();
  void updatePosition();
  DriverFault handleDriverFault();
  float normalizeAngle(float angle) const;
};

class DriveMotor
{
public:
  TMC5160Stepper driver;
  int cs_pin;
  uint32_t target_steps_per_sec = 0;
  uint32_t last_time = 0;
  float target_rpm = 0.0f;

  // Control loop variables
  int32_t last_enc = 0;
  float step_rate_cmd = 0.0f;
  bool reverse_cmd = false;
  float current_rpm = 0.0f;

  // Non-blocking control state
  bool driver_ready = true;

  // Control constants
  static const int ENCODER_TICKS_PER_REVOLUTION = 4096;

  DriveMotor(int cs);
  void begin();
  void setSpeed(float rpm);
  void updateControlLoop();
  DriverFault handleDriverFault();
  float getCurrentRPM() const;
};

class Car
{
public:
  float speed = 0.0f;
  float steeringAngle = 0.0f;
  float wheelbase = 0.185f;
  float trackWidth = 0.15f;
  DriveMotor rightMotor;
  DriveMotor leftMotor;
  SteeringMotor steeringMotor;

  Car(int rightCS, int leftCS, int steerCS);
  void updateControlLoops();
  void begin();
  void setSteeringAngle(float angle);
  void setSpeed(float rpm, float wheelbase, float trackWidth);
  float getRightMotorRPM() const;
  float getLeftMotorRPM() const;
  float getActualSteeringAngle() const;

  bool isDriverHealthy();
  void emergencyStop();

private:
  uint32_t last_motor_update_ = 0;
  uint32_t last_steering_update_ = 0;
  bool driver_healthy_ = true;
  uint32_t driver_error_time_ = 0;
  uint32_t driver_holdoff_ms_ = 0;

  void applyMotorSpeeds();
  void clearDriverFaults();
};

#endif // CAR_H
