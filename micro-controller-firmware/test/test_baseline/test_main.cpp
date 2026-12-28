// Behaviour that other nodes rely on. These tests describe the firmware's
// contract and must keep passing unchanged when bugs are fixed.
#include <unity.h>

#include "sim.h"

void setUp() { sim::powerOn(); }
void tearDown()
{
  // Each test starts from sim::powerOn(), so there is nothing to undo.
}

static void test_forward_command_drives_both_wheels_forward()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  TEST_ASSERT_GREATER_THAN(50, (int)sim::rightWheelRpm());
  TEST_ASSERT_FLOAT_WITHIN(0.5, sim::rightWheelRpm(), sim::leftWheelRpm());
}

static void test_reverse_command_drives_both_wheels_backward()
{
  sim::bootAndConnect();
  sim::drive(-0.3, 0.0, 1000);
  TEST_ASSERT_LESS_THAN(-50, (int)sim::rightWheelRpm());
  TEST_ASSERT_FLOAT_WITHIN(0.5, sim::rightWheelRpm(), sim::leftWheelRpm());
}

static void test_forward_left_turn_slows_the_inner_wheel()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.5, 1000);
  TEST_ASSERT_GREATER_THAN((int)sim::leftWheelRpm() + 5, (int)sim::rightWheelRpm());
}

static void test_missing_commands_stop_the_car_while_connected()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::run(500);
  TEST_ASSERT_EQUAL_FLOAT(0, sim::rightWheelRpm());
  TEST_ASSERT_EQUAL_FLOAT(0, sim::leftWheelRpm());
}

static void test_speed_is_limited_to_max_rpm()
{
  sim::bootAndConnect();
  car_config_msg__msg__CarConfig config = sim::defaultConfig();
  sim::sendConfig(config);
  sim::drive(50.0, 0.0, 1000);
  const float at_default_limit = sim::rightWheelRpm();
  config.max_rpm = 150.0;
  sim::sendConfig(config);
  sim::drive(50.0, 0.0, 1000);
  TEST_ASSERT_FLOAT_WITHIN(1.0, at_default_limit / 2, sim::rightWheelRpm());
}

static void test_steering_reaches_the_commanded_angle()
{
  sim::bootAndConnect();
  // atan(0.185 * 0.5 / 0.3) = 17.1 degrees; positive commands steer to a
  // negative encoder angle, which is also what gets reported.
  sim::drive(0.3, 0.5, 3000);
  TEST_ASSERT_FLOAT_WITHIN(1.6, -17.1, sim::wheel_angle_deg());
  TEST_ASSERT_FLOAT_WITHIN(1.6, -17.1, sim::car_states().back().steering_angle);
}

static void test_steering_output_is_off_at_standstill()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 500);
  TEST_ASSERT_GREATER_THAN(0, sim::steer().toff);
  sim::drive(0.0, 0.0, 500);
  TEST_ASSERT_EQUAL(0, sim::steer().toff);
}

static void test_car_state_message()
{
  sim::imu().gyro_dps[2] = 90;
  sim::imu().accel_g[2] = 1;
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::car_states().clear();
  sim::drive(0.3, 0.0, 1000);
  TEST_ASSERT_INT_WITHIN(2, 20, sim::car_states().size());

  const car_state_msg__msg__CarState &msg = sim::car_states().back();
  TEST_ASSERT_EQUAL_STRING("base_link", msg.header.frame_id.data);
  TEST_ASSERT_EQUAL(9, msg.header.frame_id.size);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.5708, msg.gyro_z);
  TEST_ASSERT_FLOAT_WITHIN(0.01, 1.0, msg.accel_z);
  TEST_ASSERT_FLOAT_WITHIN(0.1, 88.15, msg.speed); // Commanded wheel speed in RPM
  TEST_ASSERT_FLOAT_WITHIN(5, sim::rightWheelRpm(), msg.right_motor_rpm);
  TEST_ASSERT_FLOAT_WITHIN(5, sim::leftWheelRpm(), msg.left_motor_rpm);
}

static void test_reported_rpm_is_negative_in_reverse()
{
  sim::bootAndConnect();
  sim::drive(-0.3, 0.0, 1000);
  TEST_ASSERT_LESS_THAN(-50, (int)sim::car_states().back().right_motor_rpm);
  TEST_ASSERT_LESS_THAN(-50, (int)sim::car_states().back().left_motor_rpm);
}

static void test_debug_message_layout()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.2, 2000);
  TEST_ASSERT_FALSE(sim::debug_data().empty());
  const std::vector<float> &data = sim::debug_data().back();
  TEST_ASSERT_EQUAL(20, data.size());
  TEST_ASSERT_EQUAL_FLOAT(1.0, data[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.1, 88.15, data[8]);
  TEST_ASSERT_EQUAL_FLOAT(AGENT_CONNECTED, data[10]);
  TEST_ASSERT_EQUAL_FLOAT(0.3, data[13]);
  TEST_ASSERT_EQUAL_FLOAT(0.2, data[14]);
  TEST_ASSERT_LESS_THAN(200, (int)data[15]);
  TEST_ASSERT_FLOAT_WITHIN(5, sim::rightWheelRpm(), data[17]);
  TEST_ASSERT_FLOAT_WITHIN(5, sim::leftWheelRpm(), data[18]);
  TEST_ASSERT_EQUAL_FLOAT(240, data[19]);
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_forward_command_drives_both_wheels_forward);
  RUN_TEST(test_reverse_command_drives_both_wheels_backward);
  RUN_TEST(test_forward_left_turn_slows_the_inner_wheel);
  RUN_TEST(test_missing_commands_stop_the_car_while_connected);
  RUN_TEST(test_speed_is_limited_to_max_rpm);
  RUN_TEST(test_steering_reaches_the_commanded_angle);
  RUN_TEST(test_steering_output_is_off_at_standstill);
  RUN_TEST(test_car_state_message);
  RUN_TEST(test_reported_rpm_is_negative_in_reverse);
  RUN_TEST(test_debug_message_layout);
  return UNITY_END();
}
