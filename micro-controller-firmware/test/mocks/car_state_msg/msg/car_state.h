// Mirrors extra_packages/car_state_msg/msg/CarState.msg.
#pragma once

#include "std_msgs/msg/header.h"

struct car_state_msg__msg__CarState
{
  std_msgs__msg__Header header;
  float accel_x;
  float accel_y;
  float accel_z;
  float gyro_x;
  float gyro_y;
  float gyro_z;
  float speed;
  float steering_angle;
  float right_motor_rpm;
  float left_motor_rpm;
};
inline bool car_state_msg__msg__CarState__init(car_state_msg__msg__CarState *msg)
{
  *msg = {};
  return true;
}
