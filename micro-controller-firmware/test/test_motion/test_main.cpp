// Direction changes, stopping, and steering must move the car the way it was told.
#include <algorithm>
#include <cmath>
#include <unity.h>

#include "sim.h"

void setUp() { sim::powerOn(); }
void tearDown()
{
  // Each test starts from sim::powerOn(), so there is nothing to undo.
}

// ---- Drive direction ----

static void test_direct_reversal_at_the_same_speed()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  sim::drive(-0.3, 0.0, 1000);
  TEST_ASSERT_LESS_THAN(-50, (int)sim::rightWheelRpm());
  TEST_ASSERT_LESS_THAN(-50, (int)sim::leftWheelRpm());
  sim::drive(0.3, 0.0, 1000);
  TEST_ASSERT_GREATER_THAN(50, (int)sim::rightWheelRpm());
  TEST_ASSERT_GREATER_THAN(50, (int)sim::leftWheelRpm());
}

static void test_reversal_ramps_through_zero()
{
  sim::bootAndConnect();
  sim::drive(0.3, 0.0, 1000);
  double previous = sim::rightWheelRpm();
  double largest_step = 0;
  for (int i = 0; i < 100; i++)
  {
    sim::drive(-0.25, 0.0, 1);
    largest_step = std::max(largest_step, std::fabs(sim::rightWheelRpm() - previous));
    previous = sim::rightWheelRpm();
  }
  TEST_ASSERT_LESS_THAN(-40, (int)sim::rightWheelRpm());
  // The configured acceleration allows about 1.2 RPM per ms, and one loop
  // iteration takes at most about 12 ms.
  TEST_ASSERT_LESS_THAN_MESSAGE(30, (int)largest_step, "RPM jump within one loop iteration");
}

static void test_wheels_do_not_kick_back_when_stopping()
{
  for (double speed : {0.3, -0.3})
  {
    sim::powerOn();
    sim::bootAndConnect();
    sim::drive(speed, 0.0, 1000);
    double right_kick = 0;
    double left_kick = 0;
    for (int i = 0; i < 100; i++)
    {
      sim::drive(0.0, 0.0, 1);
      right_kick = std::max(right_kick, -std::copysign(1.0, speed) * sim::rightWheelRpm());
      left_kick = std::max(left_kick, -std::copysign(1.0, speed) * sim::leftWheelRpm());
    }
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, right_kick, "right wheel RPM in the wrong direction");
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, left_kick, "left wheel RPM in the wrong direction");
    TEST_ASSERT_EQUAL_FLOAT(0, sim::rightWheelRpm());
  }
}

// ---- Turning ----

static void test_wheel_speeds_match_the_turn_in_both_directions()
{
  for (double speed : {0.3, -0.3})
  {
    for (double yaw_rate : {0.5, -0.5})
    {
      sim::powerOn();
      sim::bootAndConnect();
      sim::drive(speed, yaw_rate, 1000);
      // A rigid car: v_right / v_left = (v + w * track / 2) / (v - w * track / 2)
      const double expected = (speed + yaw_rate * 0.075) / (speed - yaw_rate * 0.075);
      TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.02, expected, sim::rightWheelRpm() / sim::leftWheelRpm(),
                                       speed > 0 ? "driving forward" : "driving in reverse");
    }
  }
}

// ---- Steering ----

// Drive straight and return the furthest angle on each side.
struct Travel
{
  double lowest;
  double highest;
};
static Travel driveStraight(double ms)
{
  Travel travel = {sim::wheel_angle_deg(), sim::wheel_angle_deg()};
  for (double end = sim::now_ms() + ms; sim::now_ms() < end;)
  {
    sim::drive(0.3, 0.0, 1);
    travel.lowest = std::min(travel.lowest, sim::wheel_angle_deg());
    travel.highest = std::max(travel.highest, sim::wheel_angle_deg());
  }
  return travel;
}

static void test_steering_centers_when_the_car_boots_with_turned_wheels()
{
  for (double start : {20.0, -20.0})
  {
    sim::powerOn();
    sim::wheel_angle_deg() = start;
    sim::bootAndConnect();
    const Travel travel = driveStraight(3000);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1.0, std::max(start, 0.0), travel.highest, "steered away from center");
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1.0, std::min(start, 0.0), travel.lowest, "steered away from center");
    TEST_ASSERT_FLOAT_WITHIN(1.6, 0.0, sim::wheel_angle_deg());
  }
}

static void test_steering_centers_after_the_wheels_were_moved_at_standstill()
{
  sim::bootAndConnect();
  driveStraight(1000);
  sim::drive(0.0, 0.0, 500);
  sim::wheel_angle_deg() = 15; // Pushed by hand while the steering output is off
  const Travel travel = driveStraight(3000);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1.0, 15.0, travel.highest, "steered away from center");
  TEST_ASSERT_FLOAT_WITHIN(1.6, 0.0, sim::wheel_angle_deg());
}

static void test_new_encoder_offset_while_driving_steers_directly_to_center()
{
  sim::bootAndConnect();
  driveStraight(1000);
  car_config_msg__msg__CarConfig config = sim::defaultConfig();
  config.encoder_offset = 197.5; // Center moves to +10 degrees
  sim::sendConfig(config);
  const Travel travel = driveStraight(3000);
  TEST_ASSERT_GREATER_THAN_MESSAGE(-2, (int)travel.lowest, "steered away from the new center");
  TEST_ASSERT_FLOAT_WITHIN(1.6, 10.0, sim::wheel_angle_deg());
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_direct_reversal_at_the_same_speed);
  RUN_TEST(test_reversal_ramps_through_zero);
  RUN_TEST(test_wheels_do_not_kick_back_when_stopping);
  RUN_TEST(test_wheel_speeds_match_the_turn_in_both_directions);
  RUN_TEST(test_steering_centers_when_the_car_boots_with_turned_wheels);
  RUN_TEST(test_steering_centers_after_the_wheels_were_moved_at_standstill);
  RUN_TEST(test_new_encoder_offset_while_driving_steers_directly_to_center);
  return UNITY_END();
}
