#include "sim.h"
#include "tusb.h"
#include "usb_link.h"
#include "vehicle_lights.h"

#include <TMCStepper.h>
#include <algorithm>
#include <cmath>
#include <esp_timer.h>
#include <limits>
#include <map>
#include <memory>
#include <string_view>
#include <micro_ros_platformio.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/string.h>

#include "SPI.h"
#include "USB.h"

const EspClass ESP;
const SPIClass SPI;
const ESPUSB USB;

// More firmware globals that have to go back to their power-on values.
extern geometry_msgs__msg__Twist twist_msg;
extern unsigned long prev_cmd_time;
extern unsigned long long time_offset;
extern float max_steering_angle;
extern float max_rpm;
extern float wheel_radius;
extern bool agent_seen;
extern UsbLink USBSerial;
extern FrontLights front_lights;
extern RearLights rear_lights;

struct esp_timer
{
  esp_timer_create_args_t args{};
  double period_ms = 0;
  double next_ms = 0;
};

namespace
{
constexpr double kStepMs = 1.0;
constexpr double kMotorSteps = 200.0 * 16.0;
constexpr double kEncoderTicks = 4096.0;
constexpr double kSteeringGear = 55.0 / 12.0;
constexpr double kSteeringStopDeg = 35.0;
constexpr double kSensorMountDeg = 187.5;
// TMC5160 unit conversions for its internal 12 MHz clock.
constexpr double kVelocityUnit = 12e6 / 16777216.0;
constexpr double kAccelUnit = 12e6 * 12e6 / (512.0 * 256.0) / 16777216.0;

struct Subscription
{
  std::string type;
  void *buffer = nullptr;
  rclc_subscription_callback_t callback = nullptr;
  bool pending = false;
};
struct RosTimer
{
  double period_ms = 0;
  double next_ms = 0;
  rcl_timer_callback_t callback = nullptr;
  bool in_executor = false;
};

constexpr double kNever = std::numeric_limits<double>::infinity();

// All simulation state lives here instead of in separate globals.
struct World
{
  double clock_ms = 0;
  double hang_deadline_ms = kNever;

  sim::TmcChip right;
  sim::TmcChip left;
  sim::TmcChip steer;
  std::array<sim::Pin, 64> pins;
  double wheel_angle_deg = 0;
  sim::Imu imu;
  std::vector<std::unique_ptr<esp_timer>> esp_timers;

  sim::Agent agent;
  sim::Usb usb;
  Stream *transport = nullptr;
  int live_entities = 0;
  std::map<rcl_subscription_t *, Subscription> subscriptions;
  std::map<rcl_timer_t *, RosTimer> ros_timers;
  std::map<const rcl_publisher_t *, std::string> publisher_types;
  geometry_msgs__msg__Twist next_twist{};
  car_config_msg__msg__CarConfig next_config{};
  std::string next_light_command;
  std::map<int, std::array<uint32_t, 7>> shown_pixels;
  std::vector<car_state_msg__msg__CarState> car_states;
  std::vector<std::vector<float>> debug_data;
  rmw_context_t handle_target{};
};
World &world()
{
  static World instance;
  return instance;
}

bool driverOutputsEnabled()
{
  const sim::Pin &en = sim::pins()[EN_PIN];
  return !(en.mode == OUTPUT && en.level == HIGH);
}

void stepChip(sim::TmcChip &chip, double dt)
{
  if (!chip.powered)
  {
    chip.motor_velocity = 0;
    return;
  }

  const double vmax = chip.vmax * kVelocityUnit;
  const double accel = chip.amax * kAccelUnit;
  double wanted;
  if (chip.rampmode == 0)
  {
    const double distance = chip.xtarget - chip.xactual;
    const double braking = std::sqrt(2 * accel * std::fabs(distance));
    wanted = std::fabs(distance) < 1 ? 0 : std::copysign(std::min(vmax, braking), distance);
  }
  else
  {
    wanted = chip.rampmode == 1 ? vmax : -vmax;
  }

  if (chip.vactual < wanted)
    chip.vactual = std::min(wanted, chip.vactual + accel * dt);
  else
    chip.vactual = std::max(wanted, chip.vactual - accel * dt);
  chip.xactual += chip.vactual * dt;

  const bool energized = chip.toff > 0 && driverOutputsEnabled();
  const double direction = chip.shaft ? -1 : 1;
  chip.motor_velocity = energized ? direction * chip.vactual : 0;
  chip.x_enc -= chip.motor_velocity * dt * kEncoderTicks / kMotorSteps;
}

sim::TmcChip &chipFor(uint16_t cs)
{
  if (cs == CS_RIGHT)
    return sim::right();
  if (cs == CS_LEFT)
    return sim::left();
  return sim::steer();
}

void markPending(std::string_view type)
{
  for (auto &[handle, subscription] : world().subscriptions)
    if (subscription.type == type)
      subscription.pending = true;
}

bool fails(const char *call) { return sim::agent().failing_call == call; }

template <typename Handle> rcl_ret_t create(Handle *handle, const char *call)
{
  if (fails(call) || !sim::agent().reachable)
  {
    handle->impl = nullptr;
    sim::advance(sim::agent().reachable ? 1 : 1000);
    return RCL_RET_ERROR;
  }
  handle->impl = &world().handle_target;
  sim::live_entities()++;
  return RCL_RET_OK;
}

template <typename Handle> void finalize(Handle *handle)
{
  if (handle->impl)
    sim::live_entities()--;
  handle->impl = nullptr;
}
} // namespace

namespace sim
{
TmcChip &right() { return world().right; }
TmcChip &left() { return world().left; }
TmcChip &steer() { return world().steer; }
std::array<Pin, 64> &pins() { return world().pins; }
double &wheel_angle_deg() { return world().wheel_angle_deg; }
Imu &imu() { return world().imu; }
Agent &agent() { return world().agent; }
Usb &usb() { return world().usb; }
int &live_entities() { return world().live_entities; }
std::vector<car_state_msg__msg__CarState> &car_states() { return world().car_states; }
std::vector<std::vector<float>> &debug_data() { return world().debug_data; }

void TmcChip::losePower()
{
  *this = TmcChip();
  powered = false;
}
void TmcChip::restorePower()
{
  *this = TmcChip();
}

double now_ms() { return world().clock_ms; }

void hangAfter(double ms) { world().hang_deadline_ms = world().clock_ms + ms; }

void advance(double ms)
{
  while (ms > 1e-9)
  {
    const double step = std::min(ms, kStepMs);
    ms -= step;
    world().clock_ms += step;

    const double dt = step / 1000.0;
    stepChip(right(), dt);
    stepChip(left(), dt);
    stepChip(steer(), dt);
    const double turned = steer().motor_velocity * dt / (kMotorSteps * kSteeringGear) * 360.0;
    wheel_angle_deg() = std::clamp(wheel_angle_deg() + turned, -kSteeringStopDeg, kSteeringStopDeg);

    for (const auto &timer : world().esp_timers)
    {
      if (timer->period_ms > 0 && world().clock_ms >= timer->next_ms)
      {
        timer->next_ms = world().clock_ms + timer->period_ms;
        timer->args.callback(timer->args.arg);
      }
    }
    if (world().clock_ms > world().hang_deadline_ms)
    {
      world().hang_deadline_ms = kNever;
      throw FirmwareHung("the firmware did not return control in time");
    }
  }
}

double rightWheelRpm() { return -right().motor_velocity / kMotorSteps * 60.0; }
double leftWheelRpm() { return left().motor_velocity / kMotorSteps * 60.0; }

void powerOn()
{
  right().restorePower();
  left().restorePower();
  steer().restorePower();
  wheel_angle_deg() = 0;
  imu() = Imu();
  agent() = Agent();
  usb() = Usb();
  world().hang_deadline_ms = kNever;
  resetMcu();
}

void resetMcu()
{
  // The clock keeps counting: function-local statics in the firmware cannot be
  // reset from here and must not see time run backwards.
  pins().fill(Pin());
  usb().jammed = false;
  world().esp_timers.clear();
  world().subscriptions.clear();
  world().ros_timers.clear();
  world().publisher_types.clear();
  live_entities() = 0;
  car_states().clear();
  debug_data().clear();

  car = Car(CS_RIGHT, CS_LEFT, CS_STEER);
  sensor_manager = SensorManager();
  state = WAITING_AGENT;
  twist_msg = {};
  prev_cmd_time = 0;
  time_offset = 0;
  max_steering_angle = 30.0f;
  max_rpm = 300.0f;
  wheel_radius = 0.0325f;
  agent_seen = false;
  USBSerial = UsbLink();
  front_lights = FrontLights(16);
  rear_lights = RearLights(15);
}

void sendCommand(double linear_x, double angular_z)
{
  world().next_twist = {};
  world().next_twist.linear.x = linear_x;
  world().next_twist.angular.z = angular_z;
  markPending("geometry_msgs__msg__Twist");
}

void sendLightCommand(const std::string &command)
{
  world().next_light_command = command;
  markPending("std_msgs__msg__String");
}

const std::array<uint32_t, 7> &shownPixels(int pin) { return world().shown_pixels[pin]; }

void sendConfig(const car_config_msg__msg__CarConfig &config)
{
  world().next_config = config;
  markPending("car_config_msg__msg__CarConfig");
}

car_config_msg__msg__CarConfig defaultConfig()
{
  return {0.185, 0.15, 0.0325, 187.5, 30.0, 300.0};
}

void bootAndConnect()
{
  hangAfter(60000);
  setup();
  while (state != AGENT_CONNECTED)
  {
    loop();
    advance(0.2);
  }
  run(50);
  world().hang_deadline_ms = kNever;
}

void run(double ms)
{
  const double end = world().clock_ms + ms;
  while (world().clock_ms < end)
  {
    loop();
    advance(0.2);
  }
}

void drive(double linear_x, double angular_z, double ms)
{
  const double end = world().clock_ms + ms;
  while (world().clock_ms < end)
  {
    sendCommand(linear_x, angular_z);
    run(std::min(50.0, end - world().clock_ms));
  }
}
} // namespace sim

// ---- Arduino core ----

unsigned long millis() { return (uint32_t)world().clock_ms; }
unsigned long micros() { return (uint32_t)(uint64_t)(world().clock_ms * 1000.0); }
void delay(uint32_t ms) { sim::advance(ms); }
void delayMicroseconds(uint32_t us) { sim::advance(us / 1000.0); }
void pinMode(uint8_t pin, uint8_t mode) { sim::pins()[pin].mode = mode; }
void digitalWrite(uint8_t pin, uint8_t value) { sim::pins()[pin].level = value; }
int digitalRead(uint8_t pin) { return sim::pins()[pin].level; }
int analogRead(uint8_t)
{
  const double angle = std::fmod(sim::wheel_angle_deg() + kSensorMountDeg + 720.0, 360.0);
  return (int)std::lround(angle / 360.0 * 4095.0);
}

esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out)
{
  world().esp_timers.push_back(std::make_unique<esp_timer>());
  *out = world().esp_timers.back().get();
  (*out)->args = *args;
  return ESP_OK;
}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period_us)
{
  timer->period_ms = period_us / 1000.0;
  timer->next_ms = world().clock_ms + timer->period_ms;
  return ESP_OK;
}

// ---- Light strips ----

void Adafruit_NeoPixel::show() const { world().shown_pixels[pin_] = pixels_; }

// ---- USB ----

void EspClass::restart() const { throw sim::McuRestarted("the firmware restarted the ESP32"); }

constexpr int kUsbBufferSize = 64;

USBCDC::operator bool() const { return sim::usb().port_open && !sim::usb().flag_stuck; }
bool tud_cdc_n_connected(uint8_t) { return sim::usb().port_open; }
int USBCDC::availableForWrite() const { return sim::usb().port_open && !sim::usb().jammed ? kUsbBufferSize : 0; }
size_t USBCDC::write(const uint8_t *, size_t size)
{
  while (sim::usb().port_open && sim::usb().jammed)
  {
    sim::advance(1);
  }
  return sim::usb().port_open ? size : 0;
}

// ---- TMC5160 ----

#define WRITE_REGISTER(field, value) \
  do                                 \
  {                                  \
    sim::TmcChip &chip = chipFor(cs_); \
    if (chip.powered)                \
      chip.field = value;            \
  } while (0)

void TMC5160Stepper::begin() const
{
  pinMode(cs_, OUTPUT);
  digitalWrite(cs_, HIGH);
  shaft(false);
  toff(8);
  XTARGET(0);
  XACTUAL(0);
}
void TMC5160Stepper::toff(uint8_t value) const { WRITE_REGISTER(toff, value); }
void TMC5160Stepper::shaft(bool value) const { WRITE_REGISTER(shaft, value); }
void TMC5160Stepper::RAMPMODE(uint8_t value) const { WRITE_REGISTER(rampmode, value); }
void TMC5160Stepper::VMAX(uint32_t value) const { WRITE_REGISTER(vmax, value); }
void TMC5160Stepper::AMAX(uint16_t value) const { WRITE_REGISTER(amax, value); }
void TMC5160Stepper::XACTUAL(int32_t value) const { WRITE_REGISTER(xactual, value); }
int32_t TMC5160Stepper::XACTUAL() const { return (int32_t)chipFor(cs_).xactual; }
void TMC5160Stepper::XTARGET(int32_t value) const { WRITE_REGISTER(xtarget, value); }
int32_t TMC5160Stepper::XTARGET() const { return chipFor(cs_).xtarget; }
void TMC5160Stepper::X_ENC(int32_t value) const { WRITE_REGISTER(x_enc, value); }
int32_t TMC5160Stepper::X_ENC() const { return (int32_t)std::floor(chipFor(cs_).x_enc); }
void TMC5160Stepper::rms_current(uint16_t milliamps, float) const { WRITE_REGISTER(run_current_ma, milliamps); }
uint8_t TMC5160Stepper::GSTAT() const { return chipFor(cs_).powered ? chipFor(cs_).gstat : 0; }
void TMC5160Stepper::GSTAT(uint8_t) const { WRITE_REGISTER(gstat, 0); }

// ---- LSM6DSO ----

namespace
{
bool imuResponds()
{
  // A motor driver whose chip select is not held high also answers on MISO.
  for (int cs : {CS_RIGHT, CS_LEFT, CS_STEER})
    if (sim::pins()[cs].mode != OUTPUT || sim::pins()[cs].level != HIGH)
      return false;
  return sim::imu().present;
}
float imuValue(float value, float lsb)
{
  if (!imuResponds())
    return -lsb; // Reads 0xFFFF
  return sim::imu().configured ? value : 0;
}
} // namespace

bool LSM6DSO::beginSPI(uint8_t, uint32_t, const SPIClass &) const
{
  uint8_t id = 0;
  readRegister(&id, WHO_AM_I_REG);
  return id == 0x6C;
}
bool LSM6DSO::initialize(uint8_t) const
{
  sim::imu().configured = imuResponds();
  return true;
}
status_t LSM6DSO::readRegister(uint8_t *out, uint8_t) const
{
  bool responds = imuResponds();
  if (responds && sim::imu().failed_probes > 0)
  {
    sim::imu().failed_probes--;
    responds = false;
  }
  *out = responds ? sim::imu().id : 0xFF;
  return IMU_SUCCESS; // The real library reports success for any SPI transfer.
}
float LSM6DSO::readFloatGyroX() const { return imuValue(sim::imu().gyro_dps[0], 0.0175f); }
float LSM6DSO::readFloatGyroY() const { return imuValue(sim::imu().gyro_dps[1], 0.0175f); }
float LSM6DSO::readFloatGyroZ() const { return imuValue(sim::imu().gyro_dps[2], 0.0175f); }
float LSM6DSO::readFloatAccelX() const { return imuValue(sim::imu().accel_g[0], 0.000244f); }
float LSM6DSO::readFloatAccelY() const { return imuValue(sim::imu().accel_g[1], 0.000244f); }
float LSM6DSO::readFloatAccelZ() const { return imuValue(sim::imu().accel_g[2], 0.000244f); }
float LSM6DSO::readTempF() const { return 77.0f; }

// ---- micro-ROS ----

#define TYPE_SUPPORT(type)                                                \
  template <> const rosidl_message_type_support_t *sim_type_support<type>() \
  {                                                                       \
    static const rosidl_message_type_support_t support{#type};            \
    return &support;                                                      \
  }
TYPE_SUPPORT(car_state_msg__msg__CarState)
TYPE_SUPPORT(std_msgs__msg__Float32MultiArray)
TYPE_SUPPORT(geometry_msgs__msg__Twist)
TYPE_SUPPORT(car_config_msg__msg__CarConfig)
TYPE_SUPPORT(std_msgs__msg__String)

void set_microros_serial_transports(Stream &serial) { world().transport = &serial; }

// Only whether the bytes get out matters. sim::agent() stands in for the replies.
static bool sendToHost(size_t size)
{
  if (world().transport == nullptr)
  {
    return false;
  }
  const std::vector<uint8_t> packet(size);
  return world().transport->write(packet.data(), packet.size()) == packet.size();
}

rcl_allocator_t rcl_get_default_allocator() { return {}; }
rcl_node_t rcl_get_zero_initialized_node() { return {}; }
rcl_publisher_t rcl_get_zero_initialized_publisher() { return {}; }
rcl_subscription_t rcl_get_zero_initialized_subscription() { return {}; }
rcl_timer_t rcl_get_zero_initialized_timer() { return {}; }
rclc_executor_t rclc_executor_get_zero_initialized_executor() { return {}; }

rcl_ret_t rclc_support_init(rclc_support_t *support, int, char const *const *, rcl_allocator_t *)
{
  return create(&support->context, "rclc_support_init");
}
rcl_ret_t rclc_support_fini(rclc_support_t *support)
{
  finalize(&support->context);
  return RCL_RET_OK;
}
rcl_ret_t rclc_node_init_default(rcl_node_t *node, const char *, const char *, rclc_support_t *)
{
  return create(node, "rclc_node_init_default");
}
rcl_ret_t rcl_node_fini(rcl_node_t *node)
{
  finalize(node);
  return RCL_RET_OK;
}
rcl_ret_t rclc_publisher_init_best_effort(rcl_publisher_t *publisher, const rcl_node_t *,
                                          const rosidl_message_type_support_t *type, const char *)
{
  world().publisher_types[publisher] = type->name;
  return create(publisher, "rclc_publisher_init_best_effort");
}
rcl_ret_t rcl_publisher_fini(rcl_publisher_t *publisher, const rcl_node_t *node)
{
  if (!node->impl)
    return RCL_RET_NODE_INVALID;
  finalize(publisher);
  return RCL_RET_OK;
}
rcl_ret_t rcl_publish(const rcl_publisher_t *publisher, const void *msg, void *)
{
  if (!sendToHost(100))
  {
    return RCL_RET_ERROR;
  }
  if (const std::string &type = world().publisher_types[publisher]; type == "car_state_msg__msg__CarState")
  {
    sim::car_states().push_back(*(const car_state_msg__msg__CarState *)msg);
  }
  else
  {
    const auto *array = (const std_msgs__msg__Float32MultiArray *)msg;
    sim::debug_data().emplace_back(array->data.data, array->data.data + array->data.size);
  }
  return RCL_RET_OK;
}
rcl_ret_t rclc_subscription_init_best_effort(rcl_subscription_t *subscription, rcl_node_t *,
                                             const rosidl_message_type_support_t *type, const char *)
{
  world().subscriptions[subscription] = Subscription();
  world().subscriptions[subscription].type = type->name;
  return create(subscription, "rclc_subscription_init_best_effort");
}
rcl_ret_t rcl_subscription_fini(rcl_subscription_t *subscription, const rcl_node_t *node)
{
  if (!node->impl)
    return RCL_RET_NODE_INVALID;
  world().subscriptions.erase(subscription);
  finalize(subscription);
  return RCL_RET_OK;
}
rcl_ret_t rclc_timer_init_default(rcl_timer_t *timer, rclc_support_t *, uint64_t period_ns,
                                  const rcl_timer_callback_t &callback)
{
  RosTimer entry;
  entry.period_ms = period_ns / 1e6;
  entry.next_ms = world().clock_ms + entry.period_ms;
  entry.callback = callback;
  world().ros_timers[timer] = entry;
  return create(timer, "rclc_timer_init_default");
}
rcl_ret_t rcl_timer_fini(rcl_timer_t *timer)
{
  world().ros_timers.erase(timer);
  finalize(timer);
  return RCL_RET_OK;
}

rcl_ret_t rclc_executor_init(rclc_executor_t *executor, rcl_context_t *, size_t, const rcl_allocator_t *)
{
  if (fails("rclc_executor_init"))
    return RCL_RET_ERROR;
  executor->handles = &world().handle_target;
  sim::live_entities()++;
  return RCL_RET_OK;
}
rcl_ret_t rclc_executor_fini(rclc_executor_t *executor)
{
  if (executor->handles)
    sim::live_entities()--;
  executor->handles = nullptr;
  return RCL_RET_OK;
}
rcl_ret_t rclc_executor_add_subscription(rclc_executor_t *, rcl_subscription_t *subscription, void *msg,
                                         const rclc_subscription_callback_t &callback,
                                         rclc_executor_handle_invocation_t)
{
  if (fails("rclc_executor_add_subscription"))
    return RCL_RET_ERROR;
  world().subscriptions[subscription].buffer = msg;
  world().subscriptions[subscription].callback = callback;
  return RCL_RET_OK;
}
rcl_ret_t rclc_executor_add_timer(rclc_executor_t *, rcl_timer_t *timer)
{
  if (fails("rclc_executor_add_timer"))
    return RCL_RET_ERROR;
  world().ros_timers[timer].in_executor = true;
  return RCL_RET_OK;
}

rcl_ret_t rclc_executor_spin_some(rclc_executor_t *, uint64_t timeout_ns)
{
  const double deadline = world().clock_ms + timeout_ns / 1e6;
  while (true)
  {
    bool ready = false;
    for (auto &[handle, subscription] : world().subscriptions)
    {
      if (!subscription.pending || !subscription.callback || !sim::agent().reachable)
        continue;
      subscription.pending = false;
      ready = true;
      if (subscription.type == "geometry_msgs__msg__Twist")
        *(geometry_msgs__msg__Twist *)subscription.buffer = world().next_twist;
      else if (subscription.type == "std_msgs__msg__String")
      {
        auto &text = ((std_msgs__msg__String *)subscription.buffer)->data;
        // micro-ROS drops a message that does not fit.
        if (world().next_light_command.size() >= text.capacity)
          continue;
        text.size = world().next_light_command.copy(text.data, text.capacity);
      }
      else
        *(car_config_msg__msg__CarConfig *)subscription.buffer = world().next_config;
      subscription.callback(subscription.buffer);
    }

    std::vector<rcl_timer_t *> due;
    for (const auto &[handle, timer] : world().ros_timers)
      if (timer.in_executor && world().clock_ms >= timer.next_ms)
        due.push_back(handle);
    for (rcl_timer_t *timer : due)
    {
      RosTimer &entry = world().ros_timers[timer];
      entry.next_ms = std::max(entry.next_ms + entry.period_ms, world().clock_ms);
      entry.callback(timer, 0);
      ready = true;
    }
    if (ready || world().clock_ms >= deadline)
      return RCL_RET_OK;
    sim::advance(1);
  }
}

rmw_context_t *rcl_context_get_rmw_context(rcl_context_t *context) { return context->impl; }
rmw_ret_t rmw_uros_set_context_entity_destroy_session_timeout(const rmw_context_t *context, int)
{
  return context ? RMW_RET_OK : RMW_RET_INVALID_ARGUMENT;
}
rmw_ret_t rmw_uros_ping_agent(int timeout_ms, uint8_t attempts)
{
  if (sim::agent().freeze_next_ping_ms > 0)
  {
    const int freeze = sim::agent().freeze_next_ping_ms;
    sim::agent().freeze_next_ping_ms = 0;
    sim::advance(freeze);
  }
  const bool answered = sendToHost(20) && sim::agent().reachable;
  sim::advance(answered ? 1 : timeout_ms * attempts);
  return answered ? RMW_RET_OK : RMW_RET_ERROR;
}
rmw_ret_t rmw_uros_sync_session(int timeout_ms)
{
  sim::advance(std::min(timeout_ms, sim::agent().sync_latency_ms));
  return sim::agent().reachable && sim::agent().sync_latency_ms <= timeout_ms ? RMW_RET_OK : RMW_RET_ERROR;
}
int64_t rmw_uros_epoch_millis() { return sim::agent().epoch_offset_ms + (int64_t)world().clock_ms; }
