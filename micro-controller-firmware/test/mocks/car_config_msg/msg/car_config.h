// Mirrors extra_packages/car_config_msg/msg/CarConfig.msg.
#pragma once

struct car_config_msg__msg__CarConfig
{
  double wheelbase;
  double track_width;
  double wheel_radius;
  double encoder_offset;
  double max_steering_angle;
  double max_rpm;
};
inline bool car_config_msg__msg__CarConfig__init(car_config_msg__msg__CarConfig *msg)
{
  *msg = {};
  return true;
}
