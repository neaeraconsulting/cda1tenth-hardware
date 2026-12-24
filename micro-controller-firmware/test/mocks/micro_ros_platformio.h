// Host-side subset of the micro-ROS API used by the firmware.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "USBCDC.h"

using rcl_ret_t = int;
using rmw_ret_t = int;
constexpr rcl_ret_t RCL_RET_OK = 0;
constexpr rcl_ret_t RCL_RET_ERROR = 1;
constexpr rcl_ret_t RCL_RET_NODE_INVALID = 200;
constexpr rmw_ret_t RMW_RET_OK = 0;
constexpr rmw_ret_t RMW_RET_ERROR = 1;
constexpr rmw_ret_t RMW_RET_INVALID_ARGUMENT = 11;

#define RCL_MS_TO_NS(ms) ((int64_t)(ms) * 1000000LL)
#define RCLC_UNUSED(x) (void)(x)

struct rmw_context_t { int unused; };
struct rcl_allocator_t { int unused; };
struct rcl_context_t { rmw_context_t *impl; };
struct rclc_support_t { rcl_context_t context; };
struct rcl_node_t { void *impl; };
struct rcl_publisher_t { void *impl; };
struct rcl_subscription_t { void *impl; };
struct rcl_timer_t { void *impl; };
struct rclc_executor_t { void *handles; };
struct rosidl_message_type_support_t { const char *name; };

using rcl_timer_callback_t = std::function<void(rcl_timer_t *, int64_t)>;
using rclc_subscription_callback_t = std::function<void(const void *)>;
using rclc_executor_handle_invocation_t = int;
constexpr rclc_executor_handle_invocation_t ON_NEW_DATA = 0;

template <typename T> const rosidl_message_type_support_t *sim_type_support();
#define ROSIDL_GET_MSG_TYPE_SUPPORT(pkg, dir, name) sim_type_support<pkg##__##dir##__##name>()

void set_microros_serial_transports(USBCDC &serial);

rcl_allocator_t rcl_get_default_allocator();
rcl_node_t rcl_get_zero_initialized_node();
rcl_publisher_t rcl_get_zero_initialized_publisher();
rcl_subscription_t rcl_get_zero_initialized_subscription();
rcl_timer_t rcl_get_zero_initialized_timer();

rcl_ret_t rclc_support_init(rclc_support_t *, int, char const *const *, rcl_allocator_t *);
rcl_ret_t rclc_support_fini(rclc_support_t *);
rcl_ret_t rclc_node_init_default(rcl_node_t *, const char *, const char *, rclc_support_t *);
rcl_ret_t rcl_node_fini(rcl_node_t *);
rcl_ret_t rclc_publisher_init_best_effort(rcl_publisher_t *, const rcl_node_t *,
                                          const rosidl_message_type_support_t *, const char *);
rcl_ret_t rcl_publisher_fini(rcl_publisher_t *, const rcl_node_t *);
rcl_ret_t rcl_publish(const rcl_publisher_t *, const void *, void *);
rcl_ret_t rclc_subscription_init_best_effort(rcl_subscription_t *, rcl_node_t *,
                                             const rosidl_message_type_support_t *, const char *);
rcl_ret_t rcl_subscription_fini(rcl_subscription_t *, const rcl_node_t *);
rcl_ret_t rclc_timer_init_default(rcl_timer_t *, rclc_support_t *, uint64_t period_ns,
                                  const rcl_timer_callback_t &);
rcl_ret_t rcl_timer_fini(rcl_timer_t *);

rclc_executor_t rclc_executor_get_zero_initialized_executor();
rcl_ret_t rclc_executor_init(rclc_executor_t *, rcl_context_t *, size_t, const rcl_allocator_t *);
rcl_ret_t rclc_executor_fini(rclc_executor_t *);
rcl_ret_t rclc_executor_add_subscription(rclc_executor_t *, rcl_subscription_t *, void *,
                                         const rclc_subscription_callback_t &,
                                         rclc_executor_handle_invocation_t);
rcl_ret_t rclc_executor_add_timer(rclc_executor_t *, rcl_timer_t *);
rcl_ret_t rclc_executor_spin_some(rclc_executor_t *, uint64_t timeout_ns);

rmw_context_t *rcl_context_get_rmw_context(rcl_context_t *);
rmw_ret_t rmw_uros_set_context_entity_destroy_session_timeout(const rmw_context_t *, int);
rmw_ret_t rmw_uros_ping_agent(int timeout_ms, uint8_t attempts);
rmw_ret_t rmw_uros_sync_session(int timeout_ms);
int64_t rmw_uros_epoch_millis();
