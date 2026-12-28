#pragma once

#include <cstddef>
#include <cstdint>

struct rosidl_runtime_c__String
{
  char *data;
  size_t size;
  size_t capacity;
};
struct builtin_interfaces__msg__Time
{
  int32_t sec;
  uint32_t nanosec;
};
struct std_msgs__msg__Header
{
  builtin_interfaces__msg__Time stamp;
  rosidl_runtime_c__String frame_id;
};
