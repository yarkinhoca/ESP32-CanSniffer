// elm327_parser.cpp - ELM327 v1.5 command interpreter implementation.
#include "elm327_parser.h"

#include "can_bus.h"
#include "isotp.h"

// ---- Battery voltage (ATRV) ------------------------------------------------
#ifndef VOLTAGE_ADC_PIN
#define VOLTAGE_ADC_PIN 34
#endif
#ifndef VOLTAGE_DIVIDER_RATIO
// (R1 + R2) / R2. Example: 47k high-side, 10k low-side -> 5.7. Sized so 12 V at
// OBD pin 16 stays under the 3.3 V ADC limit.
#define VOLTAGE_DIVIDER_RATIO 5.7f
#endif

float readBatteryVoltage() {
#ifdef USE_ADC_VOLTAGE
  // 11 dB attenuation -> full-scale ~3.3 V on most ESP32 modules.
  analogSetPinAttenuation(VOLTAGE_ADC_PIN, ADC_11db);
  uint32_t acc = 0;
  for (int i = 0; i < 16; i++) acc += analogReadMilliVolts(VOLTAGE_ADC_PIN);
  float vAdc = (acc / 16.0f) / 1000.0f;  // volts at the ADC pin
  return vAdc * VOLTAGE_DIVIDER_RATIO;
#else
  // No divider wired: report a plausible running-engine voltage.
  return 12.0f;
#endif
}

// ---- Small hex helpers -----------------------------------------------------
static String toHex2(uint8_t b) {
  char t[3];
  snprintf(t, sizeof(t), "%02X", b);
  return String(t);
}

static String formatBytes(const uint8_t *d, uint16_t n, bool spaces) {
  String s;
  s.reserve(n * 3);
  for (uint16_t i = 0; i < n; i++) {
    if (spaces && i) s += ' ';
    s += toHex2(d[i]);
  }
  return s;
}

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Parse an even-length hex string into bytes. Returns false on malformed input.
static bool parseHexBytes(const String &s, uint8_t *out, uint8_t &n,
                          uint8_t maxN) {
  if (s.length() == 0 || (s.length() % 2) != 0) return false;
  n = 0;
  for (size_t i = 0; i < s.length(); i += 2) {
    if (n >= maxN) return false;
    int hi = hexVal(s[i]);
    int lo = hexVal(s[i + 1]);
    if (hi < 0 || lo < 0) return false;
    out[n++] = (uint8_t)((hi << 4) | lo);
  }
  return true;
}

static bool parseHex32(const String &s, uint32_t &out) {
  if (s.length() == 0) return false;
  uint32_t v = 0;
  for (size_t i = 0; i < s.length(); i++) {
    int d = hexVal(s[i]);
    if (d < 0) return false;
    v = (v << 4) | (uint32_t)d;
  }
  out = v;
  return true;
}

// ---- Elm327 ----------------------------------------------------------------
void Elm327::reset() {
  echo = false;
  linefeed = false;
  spaces = true;
  headers = false;
  protocol = 6;
  adaptiveTiming = 1;
  timeoutMs = 200;
  txHeader = 0x7DF;
  rxFilter = 0;
  rxFilterSet = false;
  canAutoFormat = true;
  monitorActive = false;
  lastResult = "";
  lastCommand = "";
}

static String lineEnd(const Elm327 &e) { return e.linefeed ? "\r\n" : "\r"; }

static const char *PROTO_STRING = "ISO 15765-4 (CAN 11/500)";

// Handle an "AT..." command, appending the full response (incl. prompt) to out.
// ATMA intentionally appends no prompt (monitor mode streams until ATPC).
static void handleAt(Elm327 &e, const String &cmd, String &out,
                     ResponseSink &sink) {
  const String end = lineEnd(e);
  auto ok = [&]() { out += "OK" + end + ">"; };
  auto text = [&](const String &s) { out += s + end + ">"; };

  // --- Fixed commands -------------------------------------------------------
  if (cmd == "ATZ" || cmd == "ATWS") {
    e.reset();
    text("ELM327 v1.5");
    return;
  }
  if (cmd == "ATI") { text("ELM327 v1.5"); return; }
  if (cmd == "ATE0") { e.echo = false; ok(); return; }
  if (cmd == "ATE1") { e.echo = true; ok(); return; }
  if (cmd == "ATL0") { e.linefeed = false; ok(); return; }
  if (cmd == "ATL1") { e.linefeed = true; ok(); return; }
  if (cmd == "ATS0") { e.spaces = false; ok(); return; }
  if (cmd == "ATS1") { e.spaces = true; ok(); return; }
  if (cmd == "ATH0") { e.headers = false; ok(); return; }
  if (cmd == "ATH1") { e.headers = true; ok(); return; }
  if (cmd == "ATAT0") { e.adaptiveTiming = 0; ok(); return; }
  if (cmd == "ATAT1") { e.adaptiveTiming = 1; ok(); return; }
  if (cmd == "ATAT2") { e.adaptiveTiming = 2; ok(); return; }
  if (cmd == "ATCAF0") { e.canAutoFormat = false; ok(); return; }
  if (cmd == "ATCAF1") { e.canAutoFormat = true; ok(); return; }
  if (cmd == "ATAR") { ok(); return; }                 // allow long messages
  if (cmd == "ATCFCF" || cmd == "ATCFC0" || cmd == "ATCFC1") { ok(); return; }
  if (cmd == "ATDP") { text(String("AUTO, ") + PROTO_STRING); return; }
  if (cmd == "ATDPN") { text("6"); return; }
  if (cmd == "ATPC") { e.monitorActive = false; ok(); return; }
  if (cmd == "ATRD") {
    text(e.lastResult.length() ? e.lastResult : "NO DATA");
    return;
  }
  if (cmd == "ATRV") {
    char vb[8];
    snprintf(vb, sizeof(vb), "%.1f", readBatteryVoltage());
    text(String(vb) + "V");
    return;
  }
  if (cmd == "ATMA") {
    // Enter monitor-all mode. No prompt is emitted until ATPC stops it.
    canFlushRx();
    e.monitorActive = true;
    return;
  }
  if (cmd == "ATSP") {  // query current protocol
    text(String("AUTO, ") + PROTO_STRING);
    return;
  }
  if (cmd == "ATCRA") {  // reset receive filter to default
    e.rxFilterSet = false;
    ok();
    return;
  }

  // --- Parametric commands --------------------------------------------------
  if (cmd.startsWith("ATSP") && cmd.length() == 5) {
    char p = cmd[4];
    if ((p >= '0' && p <= '9') || (p >= 'A' && p <= 'F')) {
      e.protocol = (p <= '9') ? (p - '0') : (p - 'A' + 10);
      ok();
      return;
    }
    text("?");
    return;
  }
  if (cmd.startsWith("ATSH")) {
    String arg = cmd.substring(4);
    uint32_t v;
    if (arg.length() >= 1 && arg.length() <= 8 && parseHex32(arg, v)) {
      e.txHeader = v;
      ok();
      return;
    }
    text("?");
    return;
  }
  if (cmd.startsWith("ATCRA")) {
    String arg = cmd.substring(5);
    uint32_t v;
    if (parseHex32(arg, v)) {
      e.rxFilter = v;
      e.rxFilterSet = true;
      ok();
      return;
    }
    text("?");
    return;
  }
  if (cmd.startsWith("ATST")) {
    String arg = cmd.substring(4);
    uint32_t v;
    if (parseHex32(arg, v)) {
      e.timeoutMs = (uint16_t)(v * 4);  // ELM ST units are 4 ms
      ok();
      return;
    }
    text("?");
    return;
  }

  // Unknown AT command.
  text("?");
}

// Handle an OBD/UDS hex request line (e.g. "010C", "03", "0902", "2212").
static void handleObd(Elm327 &e, const String &cmd, String &out) {
  const String end = lineEnd(e);

  uint8_t req[8];
  uint8_t n = 0;
  if (!parseHexBytes(cmd, req, n, 8) || n == 0) {
    out += "?" + end + ">";
    return;
  }

  if (canIsBusOff()) {
    canRecover();
    out += "UNABLE TO CONNECT" + end + ">";
    return;
  }

  uint32_t rxLow = 0x7E8, rxHigh = 0x7EF;
  if (e.rxFilterSet) {
    rxLow = rxHigh = e.rxFilter;
  }

  IsoTpResult r = isotpRequest(e.txHeader, req, n, rxLow, rxHigh, 1000);
  if (r.busError) {
    out += "UNABLE TO CONNECT" + end + ">";
    return;
  }
  if (!r.success || r.len == 0) {
    out += "NO DATA" + end + ">";
    return;
  }

  String data;
  if (e.headers) {
    char idb[9];
    if (r.respId > 0x7FF) {
      snprintf(idb, sizeof(idb), "%08X", r.respId);
    } else {
      snprintf(idb, sizeof(idb), "%03X", r.respId);
    }
    data += idb;
    if (e.spaces) data += ' ';
  }
  data += formatBytes(r.data, r.len, e.spaces);

  e.lastResult = data;
  out += data + end + ">";
}

void Elm327::process(const String &line, ResponseSink &sink) {
  // Normalise: uppercase, strip whitespace (ELM327 ignores spaces in commands).
  String cmd = line;
  cmd.trim();
  cmd.toUpperCase();
  cmd.replace(" ", "");

  if (cmd.length() == 0) {
    // Empty line repeats the previous command (ELM327 behaviour).
    if (lastCommand.length() == 0) {
      sink.writeStr(">");
      return;
    }
    cmd = lastCommand;
  }

  String out;
  if (echo) {
    out += cmd;
    out += "\r";
  }

  if (cmd.startsWith("AT")) {
    handleAt(*this, cmd, out, sink);
  } else {
    handleObd(*this, cmd, out);
  }

  lastCommand = cmd;
  if (out.length()) {
    sink.writeStr(out);
  }
}

void Elm327::pumpMonitor(ResponseSink &sink) {
  if (!monitorActive) return;
  // Drain a bounded number of frames per call so we never starve the caller's
  // loop (which also needs to watch for ATPC / socket close).
  twai_message_t msg;
  int budget = 16;
  while (budget-- > 0 && canReceive(msg, 0)) {
    char idb[10];
    if (msg.extd) {
      snprintf(idb, sizeof(idb), "%08X", (unsigned)msg.identifier);
    } else {
      snprintf(idb, sizeof(idb), "%03X", (unsigned)msg.identifier);
    }
    String line = idb;
    for (int i = 0; i < msg.data_length_code; i++) {
      line += ' ';
      line += toHex2(msg.data[i]);
    }
    line += "\r\n";  // monitor frames are always CR/LF terminated, no prompt
    sink.writeStr(line);
  }
}

// ---- Shared transport glue -------------------------------------------------
SemaphoreHandle_t g_busMutex = nullptr;
volatile int g_clientCount = 0;

void feedData(Elm327 &elm, String &buf, ResponseSink &sink, const uint8_t *data,
              size_t len) {
  for (size_t i = 0; i < len; i++) {
    char c = (char)data[i];
    if (c == '\r') {
      String cmd = buf;
      buf = "";
      if (g_busMutex) xSemaphoreTake(g_busMutex, portMAX_DELAY);
      elm.process(cmd, sink);
      if (g_busMutex) xSemaphoreGive(g_busMutex);
    } else if (c == '\n') {
      // ignore; '\r' is the command terminator
    } else if (buf.length() < 256) {
      buf += c;
    }
  }
}

void pumpMonitorLocked(Elm327 &elm, ResponseSink &sink) {
  if (!elm.monitorActive) return;
  if (g_busMutex) xSemaphoreTake(g_busMutex, portMAX_DELAY);
  elm.pumpMonitor(sink);
  if (g_busMutex) xSemaphoreGive(g_busMutex);
}
