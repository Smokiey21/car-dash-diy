#pragma once
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define MALLOC_CAP_INTERNAL 1
#define MALLOC_CAP_SPIRAM 2
static inline void *heap_caps_malloc(size_t n, int) { return malloc(n); }
static inline void *ps_malloc(size_t n) { return malloc(n); }
typedef enum { ESP_RST_UNKNOWN, ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_SW, ESP_RST_PANIC, ESP_RST_INT_WDT, ESP_RST_TASK_WDT, ESP_RST_WDT, ESP_RST_DEEPSLEEP, ESP_RST_BROWNOUT, ESP_RST_SDIO, ESP_RST_USB } esp_reset_reason_t;
static inline esp_reset_reason_t esp_reset_reason() { return ESP_RST_POWERON; }
static inline void esp_restart() { fprintf(stderr, "esp_restart() called\n"); exit(3); }
