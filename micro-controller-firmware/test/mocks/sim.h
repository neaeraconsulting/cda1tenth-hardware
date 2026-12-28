// Simulated vehicle that the unmodified firmware sources run against.
//
// Everything is driven by a virtual clock: delay(), blocking micro-ROS calls and
// executor waits move time forward in 1 ms steps, which also moves the motors.
#pragma once

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "car.h"
#include "sensor_manager.h"
#include <car_config_msg/msg/car_config.h>
#include <car_state_msg/msg/car_state.h>
#include <geometry_msgs/msg/twist.h>

// Firmware globals and entry points. These have to match main.cpp exactly.
enum states
{
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};
extern states state;
extern Car car;
extern SensorManager sensor_manager;
void setup();
void loop();

namespace sim
{
// Thrown when the firmware never returns control, e.g. while (true) loops.
struct FirmwareHung : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

// Thrown by ESP.restart(). Call resetMcu() and bootAndConnect() to carry on.
struct McuRestarted : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

struct TmcChip
{
  bool powered = true;
  uint8_t gstat = 0b001; // The reset flag is set at power up.
  uint8_t toff = 0;
  uint8_t rampmode = 0;
  bool shaft = false;
  uint32_t vmax = 0;
  uint16_t amax = 0;
  uint16_t run_current_ma = 0;
  int32_t xtarget = 0;
  double xactual = 0; // Ramp generator position, microsteps
  double vactual = 0; // Ramp generator velocity, microsteps/s
  double x_enc = 0;

  double motor_velocity = 0; // What the shaft really does, microsteps/s

  void losePower();
  void restorePower();
};

struct Pin
{
  uint8_t mode = 0;
  uint8_t level = LOW;
};

TmcChip &right();
TmcChip &left();
TmcChip &steer();
std::array<Pin, 64> &pins();
double &wheel_angle_deg(); // Physical steering angle, in the encoder's direction

struct Imu
{
  bool present = true;
  uint8_t id = 0x6C;
  bool configured = false; // The sensor outputs zeros until initialize() reaches it.
  int failed_probes = 0; // Fail this many identity checks before responding.
  std::array<float, 3> gyro_dps = {0, 0, 0};
  std::array<float, 3> accel_g = {0, 0, 1};
};
Imu &imu();

struct Agent
{
  bool reachable = true;
  std::string failing_call;     // Name of a micro-ROS call that returns an error
  int sync_latency_ms = 1;      // Round trip of a time sync request
  int freeze_next_ping_ms = 0;  // Block the next ping, like a stuck USB write
  int64_t epoch_offset_ms = 1700000000000LL; // ROS time minus millis()
};
Agent &agent();

struct Usb
{
  bool port_open = true; // The host has the serial port open
  bool flag_stuck = false; // USBCDC still reports "not connected", as the real one can
                           // after the port is closed and opened again
  bool jammed = false;   // Nothing leaves the send buffer. Cleared by a reset.
};
Usb &usb();

int &live_entities(); // micro-ROS handles created and not yet finalized
std::vector<car_state_msg__msg__CarState> &car_states();
std::vector<std::vector<float>> &debug_data();

double now_ms();
void advance(double ms);
void hangAfter(double ms); // FirmwareHung is thrown once this much time passes

// Wheel speed in RPM, positive when that wheel drives the car forward.
double rightWheelRpm();
double leftWheelRpm();

// Power everything up. The driver chips lose their registers.
void powerOn();
// Restart only the ESP32. The driver chips keep running on their own.
void resetMcu();

void sendCommand(double linear_x, double angular_z);
// Text for /car/light_command
void sendLightCommand(const std::string &command);
// What the light strip on this pin shows, as 0xRRGGBB
const std::array<uint32_t, 7> &shownPixels(int pin);

void sendConfig(const car_config_msg__msg__CarConfig &config);
car_config_msg__msg__CarConfig defaultConfig();

// Run setup() and loop() until the firmware reports a connection.
void bootAndConnect();
// Run loop() for this long without sending anything.
void run(double ms);
// Run loop() for this long, repeating the command at 20 Hz.
void drive(double linear_x, double angular_z, double ms);
} // namespace sim
