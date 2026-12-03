#pragma once
#include <cstdint>
enum esp_mac_type_t { ESP_MAC_WIFI_STA, ESP_MAC_WIFI_SOFTAP, ESP_MAC_BT };
inline int esp_read_mac(uint8_t* mac, esp_mac_type_t) {
  const uint8_t m[6] = {0x24, 0x6f, 0x28, 0x12, 0xa1, 0xb2};
  for (int i = 0; i < 6; i++) mac[i] = m[i];
  return 0;
}
