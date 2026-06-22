// can_bus.cpp - implementation of the TWAI wrapper.
#include "can_bus.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

static QueueHandle_t s_rxQueue = nullptr;   // application-level RX queue
static TaskHandle_t s_rxTask = nullptr;
static volatile bool s_driverRunning = false;

// Background task: blocks on the hardware FIFO (filled by the TWAI ISR) and
// forwards every received frame into the application queue. This keeps a single
// consumer model: command processing is serialised by g_busMutex so only one
// transport reads from s_rxQueue at a time.
static void canRxTask(void *arg) {
  twai_message_t msg;
  for (;;) {
    if (twai_receive(&msg, pdMS_TO_TICKS(50)) == ESP_OK) {
      // Drop frames if the consumer is not keeping up rather than block here.
      if (s_rxQueue) {
        xQueueSend(s_rxQueue, &msg, 0);
      }
    }
  }
}

bool canBegin() {
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_config.rx_queue_len = 32;
  g_config.tx_queue_len = 16;

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    return false;
  }
  if (twai_start() != ESP_OK) {
    twai_driver_uninstall();
    return false;
  }

  if (!s_rxQueue) {
    s_rxQueue = xQueueCreate(64, sizeof(twai_message_t));
  }
  s_driverRunning = true;

  if (!s_rxTask) {
    xTaskCreatePinnedToCore(canRxTask, "can_rx", 4096, nullptr, 10, &s_rxTask, 0);
  }
  return true;
}

void canStop() {
  s_driverRunning = false;
  twai_stop();
  twai_driver_uninstall();
}

bool canIsBusOff() {
  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK) {
    return true;  // treat as off if we cannot query
  }
  return info.state == TWAI_STATE_BUS_OFF;
}

bool canRecover() {
  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK) {
    return false;
  }
  if (info.state == TWAI_STATE_BUS_OFF) {
    // Begin recovery; the controller returns to STOPPED then must be restarted.
    if (twai_initiate_recovery() == ESP_OK) {
      vTaskDelay(pdMS_TO_TICKS(50));
      twai_start();
      return true;
    }
    return false;
  }
  if (info.state == TWAI_STATE_STOPPED) {
    return twai_start() == ESP_OK;
  }
  return true;
}

bool canSend(uint32_t id, const uint8_t *data, uint8_t len, bool extended) {
  if (!s_driverRunning) return false;
  if (len > 8) len = 8;

  twai_message_t msg = {};
  msg.identifier = id;
  msg.extd = extended ? 1 : 0;
  msg.rtr = 0;
  msg.data_length_code = len;
  for (uint8_t i = 0; i < len; i++) msg.data[i] = data[i];

  return twai_transmit(&msg, pdMS_TO_TICKS(50)) == ESP_OK;
}

bool canReceive(twai_message_t &msg, uint32_t timeoutMs) {
  if (!s_rxQueue) return false;
  return xQueueReceive(s_rxQueue, &msg, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

void canFlushRx() {
  if (s_rxQueue) {
    xQueueReset(s_rxQueue);
  }
}
