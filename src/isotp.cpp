// isotp.cpp - ISO-TP request/response implementation built on the TWAI wrapper.
#include "isotp.h"
#include "can_bus.h"

// ISO-TP PCI (Protocol Control Information) frame types, encoded in the high
// nibble of the first data byte:
//   0x0 = Single Frame (SF)
//   0x1 = First Frame (FF)
//   0x2 = Consecutive Frame (CF)
//   0x3 = Flow Control (FC)
static const uint8_t PCI_SF = 0x0;
static const uint8_t PCI_FF = 0x1;
static const uint8_t PCI_CF = 0x2;

static bool idAccepted(uint32_t id, uint32_t low, uint32_t high) {
  return id >= low && id <= high;
}

IsoTpResult isotpRequest(uint32_t txId, const uint8_t *payload, uint8_t len,
                         uint32_t rxFilterLow, uint32_t rxFilterHigh,
                         uint32_t timeoutMs) {
  IsoTpResult res;

  if (canIsBusOff()) {
    canRecover();
    res.busError = true;
    return res;
  }
  if (len == 0 || len > 7) {
    return res;  // not representable as a single frame request
  }

  // Discard any stale frames so we only see this transaction's response.
  canFlushRx();

  // Build and send the Single Frame request: [SF|len][payload...] padded to 8.
  uint8_t frame[8];
  frame[0] = (PCI_SF << 4) | (len & 0x0F);
  for (uint8_t i = 0; i < len; i++) frame[1 + i] = payload[i];
  for (uint8_t i = 1 + len; i < 8; i++) frame[i] = 0x00;

  if (!canSend(txId, frame, 8, txId > 0x7FF)) {
    res.busError = canIsBusOff();
    if (!res.busError) {
      // transmit queue full but bus alive -> treat as no data
      return res;
    }
    return res;
  }

  const uint32_t start = millis();
  twai_message_t msg;
  bool firstFrameSeen = false;
  uint16_t expectedTotal = 0;
  uint8_t nextSeq = 1;

  while ((millis() - start) < timeoutMs) {
    uint32_t remaining = timeoutMs - (millis() - start);
    if (!canReceive(msg, remaining)) {
      break;  // timed out
    }
    if (msg.rtr) continue;
    if (!idAccepted(msg.identifier, rxFilterLow, rxFilterHigh)) continue;
    if (msg.data_length_code == 0) continue;

    uint8_t pci = msg.data[0] >> 4;

    if (!firstFrameSeen && pci == PCI_SF) {
      // Single frame: low nibble is the payload length.
      uint8_t n = msg.data[0] & 0x0F;
      if (n > 7) n = 7;
      if (n > msg.data_length_code - 1) n = msg.data_length_code - 1;
      for (uint8_t i = 0; i < n; i++) res.data[i] = msg.data[1 + i];
      res.len = n;
      res.respId = msg.identifier;
      res.success = true;
      return res;
    }

    if (!firstFrameSeen && pci == PCI_FF) {
      // First frame of a multi-frame message.
      expectedTotal = (uint16_t)((msg.data[0] & 0x0F) << 8) | msg.data[1];
      if (expectedTotal > sizeof(res.data)) expectedTotal = sizeof(res.data);
      uint16_t copied = 0;
      for (uint8_t i = 2; i < 8 && copied < expectedTotal; i++) {
        res.data[copied++] = msg.data[i];
      }
      res.len = copied;
      res.respId = msg.identifier;
      firstFrameSeen = true;
      nextSeq = 1;

      // Send Flow Control (Clear To Send, no separation time, no block limit).
      // FC is addressed to the ECU's physical request ID (responder - 8).
      uint8_t fc[8] = {0x30, 0x00, 0x00, 0, 0, 0, 0, 0};
      uint32_t fcTarget = (msg.identifier >= 8) ? (msg.identifier - 8) : txId;
      canSend(fcTarget, fc, 8, msg.identifier > 0x7FF);
      continue;
    }

    if (firstFrameSeen && pci == PCI_CF) {
      uint8_t seq = msg.data[0] & 0x0F;
      if (seq != (nextSeq & 0x0F)) {
        // Out-of-order frame: ignore and keep waiting.
        continue;
      }
      nextSeq++;
      for (uint8_t i = 1; i < 8 && res.len < expectedTotal; i++) {
        res.data[res.len++] = msg.data[i];
      }
      if (res.len >= expectedTotal) {
        res.success = true;
        return res;
      }
      continue;
    }
  }

  // Timed out. If we partially reassembled a multi-frame message, return what we
  // have as a success so the caller can still surface the bytes.
  if (firstFrameSeen && res.len > 0) {
    res.success = true;
  }
  return res;
}
