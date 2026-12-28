// Periodic esp_timers fire from sim::advance(), so they keep running while the
// firmware loop is blocked, as they do on the real chip.
#pragma once

#include <cstdint>

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;

struct esp_timer;
using esp_timer_handle_t = esp_timer *;
using esp_timer_cb_t = void (*)(void *arg);

struct esp_timer_create_args_t
{
  esp_timer_cb_t callback;
  void *arg;
  int dispatch_method;
  const char *name;
  bool skip_unhandled_events;
};

esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period_us);
