#pragma once

struct geometry_msgs__msg__Vector3
{
  double x;
  double y;
  double z;
};
struct geometry_msgs__msg__Twist
{
  geometry_msgs__msg__Vector3 linear;
  geometry_msgs__msg__Vector3 angular;
};
inline bool geometry_msgs__msg__Twist__init(geometry_msgs__msg__Twist *msg)
{
  *msg = {};
  return true;
}
