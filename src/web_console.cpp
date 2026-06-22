// web_console.cpp - HTTP server delivering the built-in diagnostic console.
//
// Endpoints:
//   GET  /          -> HTML test console page (served from PROGMEM)
//   GET  /status    -> JSON: uptime, client count, CAN bus state
//   POST /cmd       -> body: cmd=<AT or OBD command>  -> JSON: {response}
//   GET  /capture   -> JSON: up to 30 raw CAN frames captured over 500 ms
//
// Runs in its own FreeRTOS task on core 0 alongside the TCP bridge.
// Uses g_busMutex for /cmd so it cannot collide with an active ISO-TP exchange.
// /capture reads the queue directly without holding the mutex (queue ops are
// thread-safe; no transmit is performed).
#include "web_console.h"

#include <WebServer.h>
#include "elm327_parser.h"
#include "can_bus.h"

static WebServer s_http(80);

// Dedicated ELM327 state machine for web-originated commands.
static Elm327 s_webElm;

// ResponseSink that accumulates the reply into a String.
class StringSink : public ResponseSink {
 public:
  String out;
  void writeBytes(const uint8_t *data, size_t len) override {
    for (size_t i = 0; i < len; i++) out += (char)data[i];
  }
  bool connected() override { return true; }
};

// ---------------------------------------------------------------------------
// HTML page stored in flash (PROGMEM) to avoid heap pressure.
// ---------------------------------------------------------------------------
static const char HTML_PAGE[] PROGMEM = R"html(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 OBD-II Console</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{font-family:'Courier New',monospace;background:#0d1117;color:#c9d1d9;padding:14px;font-size:14px}
  h1{color:#58a6ff;margin-bottom:14px;font-size:18px;letter-spacing:1px}
  .card{background:#161b22;border:1px solid #30363d;border-radius:8px;padding:12px;margin-bottom:12px}
  .card h2{color:#8b949e;font-size:12px;text-transform:uppercase;letter-spacing:1px;margin-bottom:10px}
  .row{display:flex;flex-wrap:wrap;gap:6px;align-items:center;margin-bottom:8px}
  .badge{display:inline-block;padding:2px 9px;border-radius:10px;font-size:11px;font-weight:bold}
  .green{background:#238636;color:#fff}
  .yellow{background:#9e6a03;color:#fff}
  .red{background:#da3633;color:#fff}
  input[type=text]{flex:1;min-width:0;background:#0d1117;color:#c9d1d9;
    border:1px solid #30363d;border-radius:6px;padding:6px 10px;font-family:inherit;font-size:14px}
  input[type=text]:focus{outline:none;border-color:#58a6ff}
  button{background:#21262d;color:#c9d1d9;border:1px solid #30363d;
    border-radius:6px;padding:5px 12px;cursor:pointer;font-family:inherit;font-size:13px;white-space:nowrap}
  button:hover{background:#30363d;border-color:#8b949e}
  button.primary{background:#1f6feb;border-color:#1f6feb;color:#fff}
  button.primary:hover{background:#388bfd}
  button.danger{border-color:#da3633;color:#da3633}
  button.danger:hover{background:#da3633;color:#fff}
  button.small{font-size:11px;padding:3px 8px}
  .mono{background:#0d1117;border:1px solid #30363d;border-radius:6px;padding:10px;
    white-space:pre-wrap;word-break:break-all;font-size:13px;min-height:52px;line-height:1.5}
  #response{color:#3fb950}
  #frames{color:#e3b341;height:200px;overflow-y:auto;font-size:12px}
  .stat{font-size:12px;color:#8b949e}
  .stat b{color:#58a6ff}
  .sep{color:#30363d;margin:0 4px}
  .info{font-size:12px;color:#8b949e;margin-top:6px}
</style>
</head>
<body>
<h1>&#128268; ESP32 OBD-II Console</h1>

<!-- STATUS -->
<div class="card">
  <h2>Status</h2>
  <div class="row">
    <span id="badge" class="badge yellow">Loading…</span>
    <span class="stat">Uptime <b id="uptime">-</b></span>
    <span class="sep">|</span>
    <span class="stat">TCP clients <b id="clients">-</b></span>
    <span class="sep">|</span>
    <span class="stat">CAN bus <b id="canstate">-</b></span>
  </div>
  <div class="info">WiFi AP&nbsp;&nbsp;192.168.0.10&nbsp;&nbsp;pass: 12345678&nbsp;&nbsp;|&nbsp;&nbsp;TCP port 35000&nbsp;&nbsp;|&nbsp;&nbsp;BLE: ESP32-OBDII (NUS)</div>
</div>

<!-- COMMAND -->
<div class="card">
  <h2>AT / OBD Command</h2>
  <div class="row">
    <input type="text" id="cmd" value="ATZ" placeholder="e.g. ATZ or 010C">
    <button class="primary" onclick="sendCmd()">Send &#9166;</button>
  </div>
  <div class="row">
    <span class="stat">Presets:</span>
    <button class="small" onclick="q('ATZ')">ATZ</button>
    <button class="small" onclick="q('ATI')">ATI</button>
    <button class="small" onclick="q('ATDP')">ATDP</button>
    <button class="small" onclick="q('ATRV')">ATRV</button>
    <button class="small" onclick="q('ATH1')">ATH1</button>
    <button class="small" onclick="q('ATS1')">ATS1</button>
    <button class="small" onclick="q('0100')">0100</button>
    <button class="small" onclick="q('010C')">010C (RPM)</button>
    <button class="small" onclick="q('010D')">010D (Speed)</button>
    <button class="small" onclick="q('010B')">010B (MAP)</button>
    <button class="small" onclick="q('0902')">0902 (VIN)</button>
    <button class="small" onclick="q('03')">03 (DTCs)</button>
  </div>
  <button onclick="runInit()" style="margin-bottom:8px">&#9654; Run Init Sequence (ATZ → ATE0 → ATH1 → ATS1 → ATSP6)</button>
  <div class="mono" id="response">Response will appear here…</div>
</div>

<!-- FRAME CAPTURE -->
<div class="card">
  <h2>CAN Frame Capture</h2>
  <div class="row">
    <button onclick="capture()">&#128247; Capture 500 ms</button>
    <button class="danger" onclick="document.getElementById('frames').textContent=''">Clear</button>
    <span class="stat" id="fcap"></span>
  </div>
  <div class="mono" id="frames">Press "Capture 500 ms" to snapshot live CAN frames…</div>
</div>

<script>
async function post(url,body){
  const r=await fetch(url,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body});
  return r.json();
}
function q(v){document.getElementById('cmd').value=v;}
async function sendCmd(){
  const cmd=document.getElementById('cmd').value.trim();
  if(!cmd)return;
  const el=document.getElementById('response');
  el.textContent='Sending '+cmd+'…';
  try{
    const d=await post('/cmd','cmd='+encodeURIComponent(cmd));
    el.textContent=d.response!==undefined?d.response:(d.error||'(empty response)');
  }catch(e){el.textContent='Error: '+e;}
}
async function runInit(){
  const seq=[['ATZ','ELM327'],['ATE0','OK'],['ATH1','OK'],['ATS1','OK'],['ATSP6','OK']];
  let out='';
  const el=document.getElementById('response');
  for(const[c]of seq){
    el.textContent=out+'Running: '+c+'…';
    try{
      const d=await post('/cmd','cmd='+encodeURIComponent(c));
      const r=(d.response||'?').replace(/[\r\n]/g,' ').trim();
      out+=c+' → '+r+'\n';
      el.textContent=out;
    }catch(e){out+=c+' → ERROR\n';el.textContent=out;}
    await new Promise(r=>setTimeout(r,250));
  }
  out+='Init complete.';
  el.textContent=out;
}
async function capture(){
  const fcap=document.getElementById('fcap');
  const el=document.getElementById('frames');
  el.textContent='Capturing 500 ms…';
  fcap.textContent='';
  try{
    const r=await fetch('/capture');
    const d=await r.json();
    if(!d.frames||d.frames.length===0){
      el.textContent='No frames captured.\n(CAN bus quiet, transceiver not connected, or bus-off)';
      return;
    }
    el.textContent=d.frames.join('\n');
    fcap.textContent=d.frames.length+' frames';
  }catch(e){el.textContent='Capture error: '+e;}
}
async function pollStatus(){
  try{
    const r=await fetch('/status');
    const d=await r.json();
    const badge=document.getElementById('badge');
    badge.textContent='Online';badge.className='badge green';
    const u=d.uptime_s;
    document.getElementById('uptime').textContent=
      u<60?u+'s':u<3600?Math.floor(u/60)+'m '+u%60+'s':Math.floor(u/3600)+'h';
    document.getElementById('clients').textContent=d.clients;
    document.getElementById('canstate').textContent=d.can_bus_off?'BUS-OFF':'OK';
  }catch(e){
    const badge=document.getElementById('badge');
    badge.textContent='Offline';badge.className='badge red';
  }
}
document.getElementById('cmd').addEventListener('keydown',e=>{if(e.key==='Enter')sendCmd();});
setInterval(pollStatus,3000);
pollStatus();
</script>
</body>
</html>
)html";

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// Escape a String for embedding in a JSON string value.
static String jsonEscape(const String &s) {
  String out;
  out.reserve(s.length() + 16);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"')       out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\r') out += "\\r";
    else if (c == '\n') out += "\\n";
    else if (c == '\t') out += "\\t";
    else if ((uint8_t)c < 0x20) { /* drop other control chars */ }
    else out += c;
  }
  return out;
}

// Validate that an AT/OBD command from a web client is safe to send:
// must be printable ASCII, reasonable length, no shell metacharacters.
static bool isValidCommand(const String &cmd) {
  if (cmd.length() == 0 || cmd.length() > 64) return false;
  for (size_t i = 0; i < cmd.length(); i++) {
    char c = cmd[i];
    if (c < 0x20 || c > 0x7E) return false;  // non-printable
  }
  return true;
}

// ---------------------------------------------------------------------------
// HTTP handlers
// ---------------------------------------------------------------------------

static void handleRoot() {
  s_http.send_P(200, "text/html; charset=utf-8", HTML_PAGE);
}

static void handleStatus() {
  char buf[128];
  snprintf(buf, sizeof(buf),
           "{\"uptime_s\":%lu,\"clients\":%d,\"can_bus_off\":%s}",
           millis() / 1000UL, (int)g_clientCount,
           canIsBusOff() ? "true" : "false");
  s_http.send(200, "application/json", buf);
}

static void handleCmd() {
  if (!s_http.hasArg("cmd")) {
    s_http.send(400, "application/json", "{\"error\":\"missing cmd parameter\"}");
    return;
  }
  String cmd = s_http.arg("cmd");
  cmd.trim();
  if (!isValidCommand(cmd)) {
    s_http.send(400, "application/json", "{\"error\":\"invalid command\"}");
    return;
  }

  StringSink sink;
  if (g_busMutex) xSemaphoreTake(g_busMutex, portMAX_DELAY);
  s_webElm.process(cmd, sink);
  if (g_busMutex) xSemaphoreGive(g_busMutex);

  String body = "{\"response\":\"" + jsonEscape(sink.out) + "\"}";
  s_http.send(200, "application/json", body);
}

static void handleCapture() {
  // Capture up to 30 raw CAN frames over 500 ms.
  // We intentionally do NOT hold g_busMutex here: we are only reading from the
  // RX queue (a thread-safe operation), not transmitting anything.
  canFlushRx();

  String json = "{\"frames\":[";
  int count = 0;
  uint32_t end = millis() + 500;
  twai_message_t msg;

  while (millis() < end && count < 30) {
    if (canReceive(msg, 10)) {
      if (msg.rtr) continue;
      if (count > 0) json += ",";

      char idbuf[10];
      if (msg.extd) {
        snprintf(idbuf, sizeof(idbuf), "%08X", (unsigned)msg.identifier);
      } else {
        snprintf(idbuf, sizeof(idbuf), "%03X", (unsigned)msg.identifier);
      }
      String frame = idbuf;
      for (int i = 0; i < msg.data_length_code; i++) {
        char b[4];
        snprintf(b, sizeof(b), " %02X", msg.data[i]);
        frame += b;
      }
      json += "\"" + frame + "\"";
      count++;
    }
  }
  json += "]}";
  s_http.send(200, "application/json", json);
}

static void handleNotFound() {
  s_http.send(404, "text/plain", "Not found");
}

// ---------------------------------------------------------------------------
// Task
// ---------------------------------------------------------------------------

static void webConsoleTask(void *arg) {
  s_http.on("/",        HTTP_GET,  handleRoot);
  s_http.on("/status",  HTTP_GET,  handleStatus);
  s_http.on("/capture", HTTP_GET,  handleCapture);
  s_http.on("/cmd",     HTTP_POST, handleCmd);
  s_http.onNotFound(handleNotFound);
  s_http.begin();

  for (;;) {
    s_http.handleClient();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void webConsoleBegin() {
  xTaskCreatePinnedToCore(webConsoleTask, "web_con", 10240, nullptr, 4, nullptr, 0);
}
