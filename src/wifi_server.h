// wifi_server.h - WiFi (SoftAP/STA) TCP bridge exposing the ELM327 interface.
//
// Creates a SoftAP at 192.168.0.10 (or joins an existing network in STA mode)
// and serves the ELM327 protocol on TCP port 35000. Runs in its own FreeRTOS
// task pinned to core 0.
#pragma once

#include <Arduino.h>

// ELM327 TCP port expected by the host app.
#ifndef ELM_TCP_PORT
#define ELM_TCP_PORT 35000
#endif

// SoftAP credentials (used when WIFI_USE_STA is not defined).
#ifndef WIFI_AP_SSID
#define WIFI_AP_SSID "ESP32-OBDII"
#endif
#ifndef WIFI_AP_PASS
#define WIFI_AP_PASS "12345678"  // >= 8 chars, or "" for an open AP
#endif

// STA credentials (used when WIFI_USE_STA is defined).
#ifndef WIFI_STA_SSID
#define WIFI_STA_SSID "your-network"
#endif
#ifndef WIFI_STA_PASS
#define WIFI_STA_PASS "your-password"
#endif

// Start WiFi and launch the TCP server task on core 0.
void wifiServerBegin();
