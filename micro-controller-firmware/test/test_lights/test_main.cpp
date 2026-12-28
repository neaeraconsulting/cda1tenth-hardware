// Headlights, brake lights, reversing lights and turn signals.
#include <unity.h>

#include "sim.h"

static const int kFront = 16;
static const int kRear = 15;
static const uint32_t kOff = 0;
static const uint32_t kRed = 0xFF0000;
static const uint32_t kAmber = 0xAA3C00;
static const uint32_t kWhite = 0xB4B4B4;
static const uint32_t kBlue = 0x002D7F;

void setUp() { sim::powerOn(); }
void tearDown()
{
  // Each test starts from sim::powerOn(), so there is nothing to undo.
}

// Connect, and wait for the blue double blink to finish.
static void start()
{
  sim::bootAndConnect();
  sim::run(1500);
}

static void command(const char *text)
{
  sim::sendLightCommand(text);
  sim::run(50);
}

static void assertPixels(int pin, int first, int last, uint32_t color, const char *what)
{
  for (int i = first; i <= last; i++)
  {
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(color, sim::shownPixels(pin)[i], what);
  }
}

static void test_everything_is_off_after_connecting()
{
  start();
  assertPixels(kFront, 0, 6, kOff, "front");
  assertPixels(kRear, 0, 6, kOff, "rear");
}

static void test_headlights()
{
  start();
  command("headlights on");
  assertPixels(kFront, 2, 4, 0xB4B4A0, "headlights");
  assertPixels(kRear, 0, 6, kOff, "rear");
  command("headlights off");
  assertPixels(kFront, 0, 6, kOff, "headlights");
}

static void test_brake_lights()
{
  start();
  command("brake on");
  assertPixels(kRear, 2, 4, kRed, "brake lights");
  assertPixels(kFront, 0, 6, kOff, "front");
  command("brake off");
  assertPixels(kRear, 0, 6, kOff, "brake lights");
}

static void test_reversing_lights()
{
  start();
  command("reverse on");
  assertPixels(kRear, 0, 0, kWhite, "right reversing light");
  assertPixels(kRear, 6, 6, kWhite, "left reversing light");
  command("reverse off");
  assertPixels(kRear, 0, 6, kOff, "reversing lights");
}

static void assertSignals(uint32_t left, uint32_t right)
{
  for (int pin : {kFront, kRear})
  {
    assertPixels(pin, 5, 6, left, "left signal");
    assertPixels(pin, 0, 1, right, "right signal");
  }
}

static void test_turn_signals_blink_on_their_own_side()
{
  start();
  command("signal left");
  assertSignals(kAmber, kOff);
  sim::run(350);
  assertSignals(kOff, kOff);
  sim::run(350);
  assertSignals(kAmber, kOff);

  command("signal right");
  assertSignals(kOff, kAmber);
  command("signal hazard");
  assertSignals(kAmber, kAmber);
  command("signal off");
  assertSignals(kOff, kOff);
}

// The controllers repeat their state several times per second.
static void test_repeated_commands_do_not_disturb_the_blinking()
{
  start();
  int changes = 0;
  bool was_on = false;
  for (int i = 0; i < 70; i++)
  {
    command("signal left");
    const bool on = sim::shownPixels(kFront)[6] != kOff;
    changes += on != was_on;
    was_on = on;
  }
  TEST_ASSERT_INT_WITHIN(1, 10, changes); // 3.5 s at 350 ms per change
}

static void test_unknown_commands_are_ignored()
{
  start();
  command("brake on");
  for (const char *text : {"", "brake", "brake offf", "signal", "headlights onn", "\xff\xff"})
  {
    command(text);
  }
  command(std::string(200, 'x').c_str());
  assertPixels(kRear, 2, 4, kRed, "brake lights");
  assertPixels(kFront, 0, 6, kOff, "front");
}

static void test_blue_while_waiting_and_lights_come_back()
{
  start();
  command("headlights on");
  sim::agent().reachable = false;
  sim::run(5000);
  int blue = 0;
  for (int i = 0; i < 10; i++) // One step of the animation is dark
  {
    sim::run(200);
    for (uint32_t pixel : sim::shownPixels(kFront))
    {
      blue += pixel == kBlue;
      TEST_ASSERT_TRUE(pixel == kBlue || pixel == kOff);
    }
  }
  TEST_ASSERT_GREATER_THAN(0, blue);

  sim::agent().reachable = true;
  sim::run(6000);
  assertPixels(kFront, 2, 4, 0xB4B4A0, "headlights");
}

static void test_driving_is_not_affected()
{
  start();
  sim::sendLightCommand("signal hazard");
  sim::drive(0.3, 0.0, 1000);
  TEST_ASSERT_GREATER_THAN(50, (int)sim::rightWheelRpm());
  TEST_ASSERT_GREATER_THAN(50, (int)sim::leftWheelRpm());
}

int main()
{
  UNITY_BEGIN();
  RUN_TEST(test_everything_is_off_after_connecting);
  RUN_TEST(test_headlights);
  RUN_TEST(test_brake_lights);
  RUN_TEST(test_reversing_lights);
  RUN_TEST(test_turn_signals_blink_on_their_own_side);
  RUN_TEST(test_repeated_commands_do_not_disturb_the_blinking);
  RUN_TEST(test_unknown_commands_are_ignored);
  RUN_TEST(test_blue_while_waiting_and_lights_come_back);
  RUN_TEST(test_driving_is_not_affected);
  return UNITY_END();
}
