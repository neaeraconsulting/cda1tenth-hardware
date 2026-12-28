// Sensor and motor driver faults must be noticed, handled safely, and recovered from.
#include <algorithm>
#include <unity.h>

#include "sim.h"

void setUp() { sim::powerOn(); }
void tearDown()
{
  // Each test starts from sim::powerOn(), so there is nothing to undo.
}

static const uint8_t kGstatDriverError = 0b010;
static const uint8_t kGstatChargePump = 0b100;

static void assertDriving()
{
  TEST_ASSERT_GREATER_THAN(50, (int)sim::rightWheelRpm());
  TEST_ASSERT_GREATER_THAN(50, (int)sim::leftWheelRpm());
}
static void assertStopped()
{
  TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, sim::rightWheelRpm(), "right wheel is still turning");
  TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, sim::leftWheelRpm(), "left wheel is still turning");
}

// ---- IMU ----

static void test_motor_drivers_do_not_disturb_imu_setup()
{
  sim::imu().gyro_dps[2] = 90;
  sim::bootAndConnect();
  sim::run(200);
  TEST_ASSERT_TRUE_MESSAGE(sim::imu().configured, "IMU setup was lost on the shared SPI bus");
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.5708, sim::car_states().back().gyro_z);
}

// Some boards carry an LSM6DS3TR-C. It uses the same registers with another ID.
static void test_imu_variant_on_some_boards_is_accepted()
{
  sim::imu().id = 0x6A;
  sim::imu().gyro_dps[2] = 90;
  sim::bootAndConnect();
  sim::run(500);
  TEST_ASSERT_TRUE(sensor_manager.isIMUReady());
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.5708, sim::car_states().back().gyro_z);
}

static void test_missing_imu_is_reported()
{
  sim::imu().present = false;
  TEST_ASSERT_FALSE(sensor_manager.initialize());
  TEST_ASSERT_FALSE(sensor_manager.isIMUReady());
}

static void test_missing_imu_does_not_publish_made_up_values()
{
  sim::imu().present = false;
  sim::bootAndConnect();
  sim::run(500);
  TEST_ASSERT_FALSE(sensor_manager.isDataValid());
  TEST_ASSERT_EQUAL_FLOAT(0, sim::car_states().back().gyro_z);
  TEST_ASSERT_EQUAL_FLOAT(0, sim::car_states().back().accel_z);
}

static void test_imu_that_needs_a_few_tries_still_works()
{
  sim::imu().gyro_dps[2] = 90;
  sim::imu().failed_probes = 2;
  sim::bootAndConnect();
  sim::run(200);
  TEST_ASSERT_TRUE(sensor_manager.isIMUReady());
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.5708, sim::car_states().back().gyro_z);
}

static void test_imu_lost_while_turning_does_not_freeze_the_yaw_rate()
{
  sim::imu().gyro_dps[2] = 90;
  sim::bootAndConnect();
  sim::run(200);
  sim::imu().present = false;
  sim::imu().configured = false;
  sim::run(500);
  TEST_ASSERT_FALSE(sensor_manager.isDataValid());
  TEST_ASSERT_EQUAL_FLOAT(0, sim::car_states().back().gyro_z);

  sim::imu().present = true;
  sim::run(2500);
  TEST_ASSERT_TRUE(sensor_manager.isDataValid());
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.5708, sim::car_states().back().gyro_z);
}

// ---- Motor drivers losing power ----

static void test_drive_motors_work_again_after_losing_power()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::right().losePower();
  sim::left().losePower();
  sim::drive(0.0, 0.0, 500);
  sim::right().restorePower();
  sim::left().restorePower();
  sim::drive(0.0, 0.0, 500);
  sim::drive(0.3, 0.0, 1000);
  assertDriving();
  TEST_ASSERT_EQUAL(DRIVE_RUN_CURRENT_MA, sim::right().run_current_ma);
}

static void test_steering_works_again_after_losing_power()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 500);
  sim::steer().losePower();
  sim::drive(0.0, 0.0, 500);
  sim::steer().restorePower();
  sim::drive(0.0, 0.0, 500);
  sim::drive(0.3, 0.5, 3000);
  TEST_ASSERT_EQUAL(STEERING_RUN_CURRENT_MA, sim::steer().run_current_ma);
  TEST_ASSERT_FLOAT_WITHIN(1.6, -17.1, sim::wheel_angle_deg());
}

static void test_car_does_not_take_off_when_driver_power_returns()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::right().losePower();
  sim::left().losePower();
  sim::steer().losePower();
  sim::drive(0.3, 0.0, 1000);
  sim::right().restorePower();
  sim::left().restorePower();
  sim::steer().restorePower();
  sim::drive(0.3, 0.0, 2000); // Still commanded to drive
  assertStopped();

  sim::drive(0.0, 0.0, 200);
  sim::drive(0.3, 0.0, 1000);
  assertDriving();
}

static void test_losing_driver_power_does_not_publish_a_speed_spike()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 5000);
  sim::car_states().clear();
  // Publish every sample window at some point across the loss.
  for (int i = 0; i < 20; i++)
  {
    sim::right().losePower();
    sim::drive(0.3, 0.0, 53);
    sim::right().restorePower();
    sim::right().x_enc = 100000;
    sim::right().gstat = 0;
    sim::drive(0.3, 0.0, 51);
  }
  for (const auto &msg : sim::car_states())
    TEST_ASSERT_FLOAT_WITHIN(500, 0, msg.right_motor_rpm);
}

// ---- Faults reported by a motor driver ----

static void test_driver_error_stops_the_whole_car_until_a_stop_command()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::right().gstat = kGstatDriverError;
  sim::drive(0.3, 0.0, 5000); // Must not clear by itself
  assertStopped();
  TEST_ASSERT_EQUAL_MESSAGE(0, sim::right().toff, "a shorted driver must stay off");

  sim::drive(0.0, 0.0, 1500);
  sim::drive(0.3, 0.0, 1000);
  assertDriving();
}

static void test_charge_pump_fault_is_cleared_without_stopping()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::right().gstat = kGstatChargePump;
  sim::drive(0.3, 0.0, 200);
  TEST_ASSERT_EQUAL(0, sim::right().gstat);
  TEST_ASSERT_EQUAL(LOW, sim::pins()[EN_PIN].level);
  assertDriving();
}

// ---- Wheel speed measurement ----

static void test_published_rpm_is_steady_at_constant_speed()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::car_states().clear();
  sim::drive(0.3, 0.0, 5000);
  float low = 1e9;
  float high = -1e9;
  for (const auto &msg : sim::car_states())
  {
    low = std::min(low, msg.right_motor_rpm);
    high = std::max(high, msg.right_motor_rpm);
  }
  TEST_ASSERT_FLOAT_WITHIN(1.0, sim::rightWheelRpm(), low);
  TEST_ASSERT_FLOAT_WITHIN(1.0, sim::rightWheelRpm(), high);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_motor_drivers_do_not_disturb_imu_setup);
  RUN_TEST(test_imu_variant_on_some_boards_is_accepted);
  RUN_TEST(test_missing_imu_is_reported);
  RUN_TEST(test_missing_imu_does_not_publish_made_up_values);
  RUN_TEST(test_imu_that_needs_a_few_tries_still_works);
  RUN_TEST(test_imu_lost_while_turning_does_not_freeze_the_yaw_rate);
  RUN_TEST(test_drive_motors_work_again_after_losing_power);
  RUN_TEST(test_steering_works_again_after_losing_power);
  RUN_TEST(test_car_does_not_take_off_when_driver_power_returns);
  RUN_TEST(test_losing_driver_power_does_not_publish_a_speed_spike);
  RUN_TEST(test_driver_error_stops_the_whole_car_until_a_stop_command);
  RUN_TEST(test_charge_pump_fault_is_cleared_without_stopping);
  RUN_TEST(test_published_rpm_is_steady_at_constant_speed);
  return UNITY_END();
}
