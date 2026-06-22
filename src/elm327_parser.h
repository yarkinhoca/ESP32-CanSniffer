// elm327_parser.h - ELM327 v1.5 command interpreter and shared transport glue.
//
// One Elm327 instance models a single client connection (it carries the per-link
// state such as echo/headers/spaces flags). Both the WiFi and BLE transports
// feed bytes into an Elm327 via feedData() and stream responses out through a
// ResponseSink abstraction. Access to the shared CAN bus is serialised by
// g_busMutex.
#pragma once

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// Abstract output channel. WiFi writes raw bytes to the TCP socket; BLE chunks
// them into <=20-byte notifications.
class ResponseSink {
 public:
  virtual ~ResponseSink() {}
  virtual void writeBytes(const uint8_t *data, size_t len) = 0;
  virtual bool connected() = 0;
  void writeStr(const String &s) {
    writeBytes(reinterpret_cast<const uint8_t *>(s.c_str()), s.length());
  }
};

// Per-connection ELM327 state machine.
struct Elm327 {
  bool echo = false;       // ATE0/ATE1   (default off after reset)
  bool linefeed = false;   // ATL0/ATL1
  bool spaces = true;      // ATS0/ATS1   (default on)
  bool headers = false;    // ATH0/ATH1
  uint8_t protocol = 6;    // ATSP, 6 = ISO 15765-4 CAN 11-bit 500k
  uint8_t adaptiveTiming = 1;  // ATAT0/1/2
  uint16_t timeoutMs = 200;    // ATST<hex> (x 4 ms units, informational)
  uint32_t txHeader = 0x7DF;    // ATSH transmit ID
  uint32_t rxFilter = 0;        // ATCRA receive filter
  bool rxFilterSet = false;
  bool canAutoFormat = true;    // ATCAF0/1
  bool monitorActive = false;   // ATMA / ATPC
  String lastResult = "";       // ATRD
  String lastCommand = "";      // repeated on empty line

  void reset();  // restore power-on / ATZ defaults
  void process(const String &line, ResponseSink &sink);
  void pumpMonitor(ResponseSink &sink);  // stream raw frames while in ATMA
};

// Mutex protecting all CAN bus access (ISO-TP requests + monitor streaming).
extern SemaphoreHandle_t g_busMutex;

// Number of currently-connected clients (WiFi + BLE). Used by the heartbeat LED
// to indicate link state. Updated atomically by the transports.
extern volatile int g_clientCount;

// Append received bytes, split on '\r', and dispatch each complete command
// (taking g_busMutex around processing).
void feedData(Elm327 &elm, String &buf, ResponseSink &sink, const uint8_t *data,
              size_t len);

// Pump any pending monitor frames while holding g_busMutex.
void pumpMonitorLocked(Elm327 &elm, ResponseSink &sink);

// Battery voltage for ATRV (ADC read when USE_ADC_VOLTAGE is defined, else 12.0).
float readBatteryVoltage();
