// wifi_server.cpp - SoftAP/STA TCP server bridging to the ELM327 parser.
#include "wifi_server.h"

#include <WiFi.h>
#include <WiFiServer.h>
#include <WiFiClient.h>

#include "elm327_parser.h"

static WiFiServer s_server(ELM_TCP_PORT);

// ResponseSink that writes straight to the TCP socket.
class TcpSink : public ResponseSink {
 public:
  explicit TcpSink(WiFiClient &c) : client_(c) {}
  void writeBytes(const uint8_t *data, size_t len) override {
    if (client_.connected()) client_.write(data, len);
  }
  bool connected() override { return client_.connected(); }

 private:
  WiFiClient &client_;
};

static void wifiTask(void *arg) {
  s_server.begin();
  s_server.setNoDelay(true);

  WiFiClient client;
  Elm327 elm;
  String buf;
  bool s_clientUp = false;

  for (;;) {
    // Accept a new client when the current one is gone.
    if (!client || !client.connected()) {
      if (client) {
        client.stop();
        if (s_clientUp) {
          s_clientUp = false;
          g_clientCount--;
        }
      }
      WiFiClient incoming = s_server.available();
      if (incoming) {
        client = incoming;
        client.setNoDelay(true);
        elm.reset();
        buf = "";
        s_clientUp = true;
        g_clientCount++;
      }
    }

    if (client && client.connected()) {
      TcpSink sink(client);

      // Drain all pending input into the parser.
      while (client.available() > 0) {
        uint8_t tmp[128];
        int got = client.read(tmp, sizeof(tmp));
        if (got <= 0) break;
        feedData(elm, buf, sink, tmp, (size_t)got);
      }

      // While monitoring, stream raw CAN frames out continuously.
      if (elm.monitorActive) {
        pumpMonitorLocked(elm, sink);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(elm.monitorActive ? 1 : 5));
  }
}

void wifiServerBegin() {
#ifdef WIFI_USE_STA
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < 15000) {
    delay(200);
  }
#else
  WiFi.mode(WIFI_AP);
  // Default IP must be 192.168.0.10 per the host app contract.
  IPAddress apIp(192, 168, 0, 10);
  IPAddress gateway(192, 168, 0, 10);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.softAPConfig(apIp, gateway, subnet);
  WiFi.softAP(WIFI_AP_SSID, (strlen(WIFI_AP_PASS) >= 8) ? WIFI_AP_PASS : nullptr);
#endif

  xTaskCreatePinnedToCore(wifiTask, "wifi_srv", 8192, nullptr, 5, nullptr, 0);
}
