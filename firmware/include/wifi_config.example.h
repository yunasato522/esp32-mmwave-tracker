#ifndef WIFI_CONFIG_H
#define WIFI_CONFIG_H

// Copy this file to `firmware/include/wifi_config.h` (gitignored) to connect
// the ESP32-C3 to your local Wi-Fi router (STA mode).
// If WIFI_STA_SSID is left empty or connection times out, the device
// automatically starts a SoftAP hotspot (http://192.168.4.1).

#define WIFI_STA_SSID ""
#define WIFI_STA_PASSWORD ""
#define WIFI_STA_CONNECT_TIMEOUT_MS 10000

// Fallback SoftAP settings (active when STA is unconfigured or unavailable)
#define WIFI_AP_SSID "ESP32-Radar"
#define WIFI_AP_PASSWORD "radar1234"

// mDNS hostname -> http://mmwave-radar.local
#define MDNS_HOSTNAME "mmwave-radar"

#endif  // WIFI_CONFIG_H
