// isotp.h - minimal ISO 15765-2 (ISO-TP) transport for OBD-II / UDS over CAN.
//
// Handles Single Frame (SF) requests and reassembly of Single/First/Consecutive
// frame responses, including emission of the Flow Control (FC) frame required to
// pull Consecutive Frames from the ECU.
#pragma once

#include <Arduino.h>

struct IsoTpResult {
  bool success = false;     // a complete response was reassembled
  bool busError = false;    // CAN bus-off / transmit failure (UNABLE TO CONNECT)
  uint32_t respId = 0;      // CAN ID of the responding ECU
  uint16_t len = 0;         // number of payload bytes in data[]
  uint8_t data[512];        // reassembled UDS/OBD payload (service byte first)
};

// Issue a single-frame ISO-TP request and reassemble the response.
//   txId          - CAN ID to transmit on (e.g. 0x7DF functional, or ATSH value)
//   payload/len   - the UDS/OBD service bytes (e.g. {0x01,0x0C}); len <= 7
//   rxFilterLow/High - inclusive range of accepted responder IDs (e.g. 0x7E8..0x7EF)
//   timeoutMs     - overall time budget to wait for / complete the response
IsoTpResult isotpRequest(uint32_t txId, const uint8_t *payload, uint8_t len,
                         uint32_t rxFilterLow, uint32_t rxFilterHigh,
                         uint32_t timeoutMs);
