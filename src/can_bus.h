// can_bus.h - ESP32 TWAI (built-in CAN) driver wrapper for the OBD-II adapter.
//
// Wraps the ESP-IDF TWAI peripheral and exposes a simple, thread-safe-ish API.
// A dedicated FreeRTOS task drains the hardware RX FIFO (filled by the TWAI ISR)
// into an application-level queue so that both ISO-TP request/response logic and
// the ATMA monitor mode can consume frames from a single, ISR-safe queue.
#pragma once

#include <Arduino.h>
#include "driver/twai.h"

// Default transceiver pins (SN65HVD230). Override via -D build flags.
#ifndef CAN_TX_PIN
#define CAN_TX_PIN GPIO_NUM_5
#endif
#ifndef CAN_RX_PIN
#define CAN_RX_PIN GPIO_NUM_4
#endif

// Install + start the TWAI driver at 500 kbps in NORMAL mode (so we can transmit
// flow-control frames). Returns true on success.
bool canBegin();

// Stop and uninstall the driver.
void canStop();

// True when the controller has entered the bus-off state.
bool canIsBusOff();

// Attempt automatic recovery from bus-off. Returns true if recovery was started.
bool canRecover();

// Transmit a CAN frame. Returns true if it was queued for transmission.
bool canSend(uint32_t id, const uint8_t *data, uint8_t len, bool extended = false);

// Receive the next frame from the application RX queue, waiting up to timeoutMs.
// Returns true if a frame was retrieved.
bool canReceive(twai_message_t &msg, uint32_t timeoutMs);

// Discard any buffered RX frames (call before issuing a new request).
void canFlushRx();
