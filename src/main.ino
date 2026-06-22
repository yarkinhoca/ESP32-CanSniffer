// =============================================================================
//  ESP32-WROOM-32 ELM327 OBD-II Adapter  (WiFi TCP + BLE UART  ->  CAN bus)
// =============================================================================
//
//  Drop-in ELM327 v1.5 compatible adapter. Presents the ELM327 AT/OBD command
//  set over two transports simultaneously:
//    * WiFi : SoftAP 192.168.0.10, TCP port 35000  (task pinned to core 0)
//    * BLE  : Nordic UART Service                   (task pinned to core 1)
//  CAN frames are received via the TWAI peripheral and queued from an ISR-safe
//  driver task; OBD requests use ISO-TP (ISO 15765-2) reassembly.
//
// -----------------------------------------------------------------------------
//  WIRING DIAGRAM
// -----------------------------------------------------------------------------
//
//   OBD-II J1962 connector                 ESP32-WROOM-32 dev board
//   ----------------------                 ------------------------
//   Pin 6  CAN-H  -----------------+
//   Pin 14 CAN-L  --------------+  |
//                               |  |
//                        +------v--v-------+
//                        |  SN65HVD230     |
//                        |  CAN transceiver|
//                        |                 |
//                   CTX <-- D (TXD) <------ GPIO5  (CAN_TX_PIN)
//                   CRX --> R (RXD) ------> GPIO4  (CAN_RX_PIN)
//                        |  VCC = 3.3V     |
//                        |  GND = GND      |
//                        |  Rs  = GND      |  (high-speed mode)
//                        +-----------------+
//
//   OBD-II Pin 16 (+12V battery)
//          |
//        [ R1 = 47k ]            <- voltage divider for ATRV (optional)
//          +-------------------- GPIO34 (VOLTAGE_ADC_PIN)  (~2.1V at 12V)
//        [ R2 = 10k ]
//          |
//         GND
//
//   12V -> 3.3V buck regulator powers the ESP32 (OBD pin 16 = +12V, pin 4/5 = GND).
//
//   IMPORTANT: a 120 ohm CAN bus termination already exists in the vehicle; do
//   NOT add another. The SN65HVD230 breakout's on-board 120R should usually be
//   removed when tapping an existing bus.
//
// -----------------------------------------------------------------------------
//  Pin assignments are #define-configurable (see can_bus.h / build flags).
// =============================================================================

#include <Arduino.h>

#include "can_bus.h"
#include "elm327_parser.h"
#include "wifi_server.h"
#include "ble_server.h"
#include "web_console.h"

// On-board status LED. Most ESP32-WROOM-32 dev boards have an LED on GPIO2.
#ifndef STATUS_LED_PIN
#define STATUS_LED_PIN 2
#endif

// Heartbeat task: gives a visible sign of life.
//   * No client connected -> slow "breathing" blink (~1 Hz on/off).
//   * One or more clients  -> fast double-blink heartbeat.
static void heartbeatTask(void *arg) {
  pinMode(STATUS_LED_PIN, OUTPUT);
  for (;;) {
    if (g_clientCount > 0) {
      // Connected: quick double pulse, then a pause.
      digitalWrite(STATUS_LED_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(80));
      digitalWrite(STATUS_LED_PIN, LOW);  vTaskDelay(pdMS_TO_TICKS(120));
      digitalWrite(STATUS_LED_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(80));
      digitalWrite(STATUS_LED_PIN, LOW);  vTaskDelay(pdMS_TO_TICKS(600));
    } else {
      // Idle: slow even blink.
      digitalWrite(STATUS_LED_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(500));
      digitalWrite(STATUS_LED_PIN, LOW);  vTaskDelay(pdMS_TO_TICKS(500));
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("[OBDII] ESP32 ELM327 adapter starting...");

  // Mutex serialising all CAN bus access across the WiFi and BLE tasks.
  g_busMutex = xSemaphoreCreateMutex();

  if (canBegin()) {
    Serial.println("[OBDII] TWAI (CAN) started @ 500 kbps");
  } else {
    Serial.println("[OBDII] ERROR: TWAI init failed (check wiring/pins)");
  }

  // WiFi TCP bridge -> task on core 0.
  wifiServerBegin();
  Serial.println("[OBDII] WiFi server up (AP 192.168.0.10:35000)");

  // BLE UART bridge -> task on core 1.
  bleServerBegin();
  Serial.println("[OBDII] BLE NUS advertising as '" BLE_DEVICE_NAME "'");

  // Built-in HTTP diagnostic console at http://192.168.0.10
  webConsoleBegin();
  Serial.println("[OBDII] Web console at http://192.168.0.10");

  // Heartbeat LED so the board visibly shows it is alive.
  xTaskCreatePinnedToCore(heartbeatTask, "heartbeat", 1536, nullptr, 1, nullptr, 1);

  Serial.println("[OBDII] Ready.");
}

// Print a one-line TWAI controller heartbeat: physical state + error counters.
// Non-blocking; intended to be called from loop() on a millis() interval.
static void printTwaiStatus() {
  twai_status_info_t status_info;
  if (twai_get_status_info(&status_info) != ESP_OK) {
    Serial.println("[TWAI] status query failed (driver not installed?)");
    return;
  }

  const char *stateStr;
  switch (status_info.state) {
    case TWAI_STATE_STOPPED:  stateStr = "STOPPED";  break;
    case TWAI_STATE_RUNNING:  stateStr = "RUNNING";  break;
    case TWAI_STATE_BUS_OFF:  stateStr = "BUS_OFF";  break;
    case TWAI_STATE_RECOVERING: stateStr = "RECOVERY"; break;
    default:                  stateStr = "UNKNOWN";  break;
  }

  // Single clean line so it reads like a heartbeat in the Serial Monitor.
  Serial.printf(
      "[TWAI] state=%-8s | msgs_to_rx=%-3u | rx_err=%-3u | tx_err=%-3u | "
      "rx_missed=%u | bus_err=%u | arb_lost=%u\n",
      stateStr,
      (unsigned)status_info.msgs_to_rx,
      (unsigned)status_info.rx_error_counter,
      (unsigned)status_info.tx_error_counter,
      (unsigned)status_info.rx_missed_count,
      (unsigned)status_info.bus_error_count,
      (unsigned)status_info.arb_lost_count);
}

void loop() {
  // Non-blocking 1000 ms TWAI debug heartbeat driven by millis() (never delay()),
  // so the CAN RX task is never starved and incoming frames are not dropped.
  static uint32_t lastDebugMs = 0;
  uint32_t now = millis();
  if (now - lastDebugMs >= 1000) {
    lastDebugMs = now;
    printTwaiStatus();

    // Periodically nudge bus-off recovery so the adapter heals itself if the
    // vehicle bus glitches.
    if (canIsBusOff()) {
      canRecover();
    }
  }

  // Short yield only (NOT a 1000 ms delay): keeps the idle/watchdog tasks fed
  // without blocking. The interval above is timed purely with millis().
  vTaskDelay(pdMS_TO_TICKS(10));
}
