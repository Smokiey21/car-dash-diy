#pragma once
#include "esp_partition.h"
typedef uint32_t esp_ota_handle_t;
#define OTA_SIZE_UNKNOWN 0xffffffff
struct esp_app_desc_t { char version[32]; };
static inline const esp_partition_t *esp_ota_get_running_partition() { return &g_partA; }
static inline esp_err_t esp_ota_begin(const esp_partition_t *, size_t, esp_ota_handle_t *) { return ESP_FAIL; }
static inline esp_err_t esp_ota_write(esp_ota_handle_t, const void *, size_t) { return ESP_FAIL; }
static inline esp_err_t esp_ota_end(esp_ota_handle_t) { return ESP_FAIL; }
static inline esp_err_t esp_ota_abort(esp_ota_handle_t) { return ESP_OK; }
static inline esp_err_t esp_ota_set_boot_partition(const esp_partition_t *) { return ESP_FAIL; }
static inline esp_err_t esp_ota_get_partition_description(const esp_partition_t *, esp_app_desc_t *) { return ESP_FAIL; }
