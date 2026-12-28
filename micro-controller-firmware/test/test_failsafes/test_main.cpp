// The car must stop whenever nobody is in control of it, and must recover on
// its own from connection problems and bad configuration.
#include <cmath>
#include <limits>
#include <unity.h>

#include "sim.h"

void carConfigCallback(const void *msgin);
extern float max_rpm;
extern float wheel_radius;

void setUp() { sim::powerOn(); }
void tearDown()
{
  // Each test starts from sim::powerOn(), so there is nothing to undo.
}

static const double kNaN = std::numeric_limits<double>::quiet_NaN();
static const double kInf = std::numeric_limits<double>::infinity();

// Fail the test, instead of the whole program, if the firmware locks up.
template <typename Step> static void mustReturn(Step step)
{
  bool hung = false;
  try
  {
    step();
  }
  catch (const sim::FirmwareHung &)
  {
    hung = true;
  }
  TEST_ASSERT_FALSE_MESSAGE(hung, "the firmware locked up");
}

static void assertStopped()
{
  TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, sim::rightWheelRpm(), "right wheel is still turning");
  TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, sim::leftWheelRpm(), "left wheel is still turning");
}

static void assertDriving()
{
  TEST_ASSERT_GREATER_THAN(50, (int)sim::rightWheelRpm());
  TEST_ASSERT_GREATER_THAN(50, (int)sim::leftWheelRpm());
}

// ---- Losing the agent ----

// The outcome used to depend on where in the 200 ms ping cycle the link was lost,
// so try the whole cycle.
static void test_car_stops_whenever_the_agent_disconnects()
{
  int runaways = 0;
  for (int phase_ms = 0; phase_ms < 200; phase_ms += 10)
  {
    sim::powerOn();
    sim::bootAndConnect();
    sim::drive(0.3, 0.0, 1000 + phase_ms);
    assertDriving();

    sim::agent().reachable = false;
    sim::hangAfter(700); // Look at the wheels 700 ms after the loss
    try
    {
      sim::run(2000);
    }
    catch (const sim::FirmwareHung &)
    {
    }
    if (sim::rightWheelRpm() != 0 || sim::leftWheelRpm() != 0)
      runaways++;
  }
  TEST_ASSERT_EQUAL_MESSAGE(0, runaways, "runaways out of 20 disconnects");
}

static void test_car_stays_stopped_until_told_to_drive_again()
{
  for (int phase_ms = 0; phase_ms < 200; phase_ms += 50)
  {
    sim::powerOn();
    sim::bootAndConnect();
    sim::drive(0.3, 0.0, 1000 + phase_ms);
    sim::agent().reachable = false;
    sim::run(10000);
    assertStopped();

    sim::agent().reachable = true;
    sim::run(5000);
    TEST_ASSERT_EQUAL(AGENT_CONNECTED, state);
    assertStopped();
    sim::drive(0.3, 0.0, 1000);
    assertDriving();
  }
}

// ---- Resetting the ESP32 while the drivers stay powered ----

static void test_mcu_reset_while_driving_stops_the_car()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::resetMcu();
  sim::bootAndConnect();
  assertStopped();
}

static void test_motors_are_released_first_thing_after_a_reset()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::resetMcu();
  sim::imu().present = false; // Adds a 1.9 s LED pattern before the motor setup
  sim::hangAfter(20);
  try
  {
    setup();
  }
  catch (const sim::FirmwareHung &)
  {
  }
  assertStopped();
}

static void test_motor_outputs_are_enabled_after_boot()
{
  sim::bootAndConnect();
  sim::run(100);
  TEST_ASSERT_EQUAL(OUTPUT, sim::pins()[EN_PIN].mode);
  TEST_ASSERT_EQUAL(LOW, sim::pins()[EN_PIN].level);
}

// ---- Problems while connecting ----

static void test_slow_time_sync_does_not_lock_up()
{
  sim::agent().sync_latency_ms = 50;
  mustReturn([] { sim::bootAndConnect(); });
  sim::drive(0.3, 0.0, 1000);
  assertDriving();
}

static void test_failed_setup_calls_are_cleaned_up_and_retried()
{
  for (const char *call : {"rclc_support_init", "rclc_node_init_default", "rclc_publisher_init_best_effort",
                           "rclc_subscription_init_best_effort", "rclc_timer_init_default",
                           "rclc_executor_init", "rclc_executor_add_subscription", "rclc_executor_add_timer"})
  {
    sim::powerOn();
    sim::agent().failing_call = call;
    mustReturn([] {
      sim::hangAfter(60000);
      setup();
      sim::run(20000);
    });
    TEST_ASSERT_NOT_EQUAL(AGENT_CONNECTED, state);

    sim::agent().failing_call.clear();
    mustReturn([] {
      sim::hangAfter(60000);
      sim::run(10000);
    });
    TEST_ASSERT_EQUAL_MESSAGE(AGENT_CONNECTED, state, call);
    // 1 context, 1 node, 2 publishers, 2 subscriptions, 3 timers, 1 executor
    TEST_ASSERT_EQUAL_MESSAGE(10, sim::live_entities(), call);
  }
}

static void test_time_stamps_ignore_the_sync_round_trip()
{
  sim::agent().sync_latency_ms = 9;
  sim::bootAndConnect();
  sim::run(500);
  sim::car_states().clear();
  while (sim::car_states().empty())
    sim::run(1);
  const auto &stamp = sim::car_states().back().header.stamp;
  const double stamp_ms = stamp.sec * 1000.0 + stamp.nanosec / 1e6;
  const float error_ms = stamp_ms - (sim::agent().epoch_offset_ms + sim::now_ms());
  TEST_ASSERT_FLOAT_WITHIN(3.0, 0.0, error_ms);
}

static void test_reconnecting_keeps_the_calibrated_steering_offset()
{
  sim::bootAndConnect();
  car_config_msg__msg__CarConfig config = sim::defaultConfig();
  config.encoder_offset = 200.0;
  sim::sendConfig(config);
  sim::run(100);
  TEST_ASSERT_EQUAL_FLOAT(200.0, car.steeringMotor.angleOffset);

  sim::agent().reachable = false;
  sim::run(5000);
  sim::agent().reachable = true;
  sim::run(5000);
  TEST_ASSERT_EQUAL(AGENT_CONNECTED, state);
  TEST_ASSERT_EQUAL_FLOAT(200.0, car.steeringMotor.angleOffset);
}

// ---- Bad input ----

static void test_negative_max_rpm_does_not_move_the_car()
{
  sim::bootAndConnect();
  car_config_msg__msg__CarConfig config = sim::defaultConfig();
  config.max_rpm = -300.0;
  sim::sendConfig(config);
  sim::drive(0.0, 0.0, 1000);
  assertStopped();
}

static void test_invalid_config_values_keep_the_last_good_ones()
{
  sim::bootAndConnect();
  car_config_msg__msg__CarConfig good = {0.2, 0.16, 0.04, 200.0, 25.0, 250.0};
  carConfigCallback(&good);

  for (double bad : {kNaN, kInf, -kInf, 1e300})
  {
    car_config_msg__msg__CarConfig config = {bad, bad, bad, bad, bad, bad};
    carConfigCallback(&config);
    TEST_ASSERT_EQUAL_FLOAT(0.2, car.wheelbase);
    TEST_ASSERT_EQUAL_FLOAT(0.16, car.trackWidth);
    TEST_ASSERT_EQUAL_FLOAT(0.04, wheel_radius);
    TEST_ASSERT_EQUAL_FLOAT(200.0, car.steeringMotor.angleOffset);
    TEST_ASSERT_EQUAL_FLOAT(250.0, max_rpm);
  }

  car_config_msg__msg__CarConfig zeros = {};
  carConfigCallback(&zeros);
  TEST_ASSERT_EQUAL_FLOAT(0.2, car.wheelbase);
  TEST_ASSERT_EQUAL_FLOAT(0.04, wheel_radius);
}

static void test_one_bad_value_does_not_block_the_others()
{
  sim::bootAndConnect();
  car_config_msg__msg__CarConfig config = sim::defaultConfig();
  config.wheel_radius = 0.0;
  config.max_rpm = 120.0;
  carConfigCallback(&config);
  TEST_ASSERT_EQUAL_FLOAT(0.0325, wheel_radius);
  TEST_ASSERT_EQUAL_FLOAT(120.0, max_rpm);
}

static void test_invalid_command_stops_the_car()
{
  for (double bad : {kNaN, kInf})
  {
    sim::powerOn();
    sim::bootAndConnect();
    sim::drive(0.3, 0.0, 1000);
    sim::drive(bad, 0.0, 1000);
    assertStopped();
    sim::drive(0.3, 0.0, 1000);
    assertDriving();
  }
}

// ---- A blocked loop, e.g. USB writes to a host that stopped reading ----

static void test_blocked_loop_releases_the_motors()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::agent().freeze_next_ping_ms = 5000;
  sim::hangAfter(1000);
  try
  {
    sim::drive(0.3, 0.0, 3000);
  }
  catch (const sim::FirmwareHung &)
  {
  }
  assertStopped();
}

static void test_car_drives_again_after_a_blocked_loop()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::agent().freeze_next_ping_ms = 3000;
  sim::drive(0.3, 0.0, 6000);
  assertDriving();
  TEST_ASSERT_EQUAL(LOW, sim::pins()[EN_PIN].level);
}

static void test_blocked_loop_keeps_holding_torque_at_standstill()
{
  sim::bootAndConnect();
  sim::agent().freeze_next_ping_ms = 3000;
  sim::run(4000);
  TEST_ASSERT_EQUAL(LOW, sim::pins()[EN_PIN].level);
}

// ---- A jammed USB send buffer ----

static void test_usb_jam_does_not_lock_up()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::usb().jammed = true;
  sim::hangAfter(5000); // Includes the LED code for a lost connection
  mustReturn([] {
    try
    {
      sim::run(1000);
    }
    catch (const sim::McuRestarted &)
    {
      // Restarting is fine, as long as the wheels have stopped by then.
    }
  });
  assertStopped();
}

static void test_usb_jam_restarts_the_mcu_and_reconnects()
{
  sim::bootAndConnect();
  sim::usb().jammed = true;
  sim::hangAfter(10000);
  bool restarted = false;
  mustReturn([&restarted] {
    try
    {
      sim::run(5000);
    }
    catch (const sim::McuRestarted &)
    {
      restarted = true;
    }
  });
  TEST_ASSERT_TRUE_MESSAGE(restarted, "the board stayed silent");

  sim::resetMcu();
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  assertDriving();
}

static void test_closed_port_does_not_restart_the_mcu()
{
  sim::bootAndConnect();
  sim::usb().port_open = false;
  sim::run(10000);
  sim::usb().port_open = true;
  sim::run(2000);
  TEST_ASSERT_EQUAL(AGENT_CONNECTED, state);
}

static void test_connects_when_the_library_misses_the_open_port()
{
  sim::usb().flag_stuck = true;
  sim::hangAfter(30000);
  mustReturn([] { sim::bootAndConnect(); });
  sim::drive(0.3, 0.0, 1000);
  assertDriving();
}

// Without this, a host that opens the port but never reads it would keep the
// board restarting forever.
static void test_no_restart_before_the_first_connection()
{
  setup();
  sim::usb().jammed = true;
  sim::hangAfter(20000);
  mustReturn([] { sim::run(10000); });
  sim::usb().jammed = false;
  sim::run(2000);
  TEST_ASSERT_EQUAL(AGENT_CONNECTED, state);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_car_stops_whenever_the_agent_disconnects);
  RUN_TEST(test_car_stays_stopped_until_told_to_drive_again);
  RUN_TEST(test_mcu_reset_while_driving_stops_the_car);
  RUN_TEST(test_motors_are_released_first_thing_after_a_reset);
  RUN_TEST(test_motor_outputs_are_enabled_after_boot);
  RUN_TEST(test_slow_time_sync_does_not_lock_up);
  RUN_TEST(test_failed_setup_calls_are_cleaned_up_and_retried);
  RUN_TEST(test_time_stamps_ignore_the_sync_round_trip);
  RUN_TEST(test_reconnecting_keeps_the_calibrated_steering_offset);
  RUN_TEST(test_negative_max_rpm_does_not_move_the_car);
  RUN_TEST(test_invalid_config_values_keep_the_last_good_ones);
  RUN_TEST(test_one_bad_value_does_not_block_the_others);
  RUN_TEST(test_invalid_command_stops_the_car);
  RUN_TEST(test_blocked_loop_releases_the_motors);
  RUN_TEST(test_car_drives_again_after_a_blocked_loop);
  RUN_TEST(test_blocked_loop_keeps_holding_torque_at_standstill);
  RUN_TEST(test_usb_jam_does_not_lock_up);
  RUN_TEST(test_usb_jam_restarts_the_mcu_and_reconnects);
  RUN_TEST(test_closed_port_does_not_restart_the_mcu);
  RUN_TEST(test_connects_when_the_library_misses_the_open_port);
  RUN_TEST(test_no_restart_before_the_first_connection);
  return UNITY_END();
}
