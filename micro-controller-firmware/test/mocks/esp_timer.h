// Periodic esp_timers fire from sim::advance(), so they keep running while the
// firmware loop is blocked, as they do on the real chip.
#pragma once

#include <cstdint>

typedef int esp_err_t;
#ifndef ESP_OK
#define ESP_OK 0
#endif

struct esp_timer;
typedef esp_timer *esp_timer_handle_t;
typedef void (*esp_timer_cb_t)(void *arg);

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
