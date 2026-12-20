#pragma once
static inline int esp_wifi_set_channel(int, int) { return 0; }
typedef int wifi_second_chan_t;
static inline int esp_wifi_get_channel(uint8_t *c, wifi_second_chan_t *s) { if (c) *c = 6; if (s) *s = 0; return 0; }
