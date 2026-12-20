#pragma once
#include "Arduino.h"
struct esp_now_recv_info_t {};
struct esp_now_peer_info_t { uint8_t peer_addr[6]; int channel; int ifidx; };
static inline esp_err_t esp_now_init() { return ESP_FAIL; }
static inline esp_err_t esp_now_register_recv_cb(void (*)(const esp_now_recv_info_t *, const uint8_t *, int)) { return ESP_OK; }
static inline esp_err_t esp_now_add_peer(const esp_now_peer_info_t *) { return ESP_OK; }
static inline esp_err_t esp_now_send(const uint8_t *, const uint8_t *, size_t) { return ESP_OK; }
