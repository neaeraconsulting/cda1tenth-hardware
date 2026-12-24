#pragma once

#include <cstddef>
#include <cstdint>

struct std_msgs__msg__Float32MultiArray
{
  struct
  {
    struct
    {
      void *data;
      size_t size;
      size_t capacity;
    } dim;
    uint32_t data_offset;
  } layout;
  struct
  {
    float *data;
    size_t size;
    size_t capacity;
  } data;
};
inline bool std_msgs__msg__Float32MultiArray__init(std_msgs__msg__Float32MultiArray *msg)
{
  *msg = {};
  return true;
}
