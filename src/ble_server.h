// ble_server.h - BLE UART (Nordic UART Service) bridge to the ELM327 interface.
//
// Exposes the standard NUS UUIDs so the host app can talk to the adapter over
// BLE exactly as it would a serial ELM327. Responses are chunked into <=20-byte
// notifications. The monitor-streaming pump runs in a task pinned to core 1.
#pragma once

#include <Arduino.h>

// Nordic UART Service UUIDs (must match the host app exactly).
#define NUS_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_CHAR_UUID "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // app -> ESP (write)
#define NUS_TX_CHAR_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // ESP -> app (notify)

#ifndef BLE_DEVICE_NAME
#define BLE_DEVICE_NAME "ESP32-OBDII"
#endif

// Initialise BLE, register the NUS service, start advertising, and launch the
// monitor-pump task on core 1.
void bleServerBegin();
