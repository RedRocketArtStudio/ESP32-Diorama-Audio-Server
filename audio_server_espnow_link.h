#ifndef AUDIO_SERVER_ESPNOW_LINK_H
#define AUDIO_SERVER_ESPNOW_LINK_H

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>
#include <string.h>
#include "app_espnow_protocol.h"

// Stage 5 P3 transport-only ESP-NOW link for the Audio Server.
// This file owns ESP-NOW initialization, RX queues, command de-duplication,
// broadcast status TX, send-result accounting and heartbeat timing.
// It must not call audio, SD, NVS, button or Tripod application logic.

static const uint8_t AUDIO_SERVER_ESPNOW_CHANNEL = 1U;
static const uint8_t AUDIO_SERVER_LEGACY_RX_DEPTH = 8U;
static const uint8_t AUDIO_SERVER_COMMAND_RX_DEPTH = 8U;
static const uint8_t AUDIO_SERVER_COMMAND_HISTORY_SIZE = 8U;
static const uint32_t AUDIO_SERVER_STATUS_HEARTBEAT_MS = 1000UL;
static const uint32_t AUDIO_SERVER_STATUS_RETRY_MS = 150UL;

static const uint8_t AUDIO_SERVER_BROADCAST_MAC[6] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

struct AudioServerLegacyRxItem {
  uint8_t mac[6];
  WireEventMsg msg;
};

struct AudioServerCommandRxItem {
  uint8_t mac[6];
  CommandMsg message;
};

struct AudioServerEspNowStats {
  std::atomic<uint32_t> rxLegacyQueued{0};
  std::atomic<uint32_t> rxCommandQueued{0};
  std::atomic<uint32_t> rxLegacyDropped{0};
  std::atomic<uint32_t> rxCommandDropped{0};
  std::atomic<uint32_t> rxLampsDoorsStatusObserved{0};
  std::atomic<uint32_t> rxBadLength{0};
  std::atomic<uint32_t> rxCommandAccepted{0};
  std::atomic<uint32_t> rxCommandDuplicate{0};
  std::atomic<uint32_t> rxCommandRejected{0};
  std::atomic<uint32_t> txStatusAccepted{0};
  std::atomic<uint32_t> txStatusApiFailed{0};
  std::atomic<uint32_t> txStatusDelivered{0};
  std::atomic<uint32_t> txStatusDeliveryFailed{0};
};

static QueueHandle_t gAudioServerLegacyRxQueue = nullptr;
static QueueHandle_t gAudioServerCommandRxQueue = nullptr;
static AudioServerEspNowStats gAudioServerEspNowStats;

static uint8_t gAudioServerCommandHistory[AUDIO_SERVER_COMMAND_HISTORY_SIZE] = {0};
static uint8_t gAudioServerCommandHistoryCount = 0U;
static uint8_t gAudioServerCommandHistoryWrite = 0U;
static uint32_t gAudioServerLastAcceptedCommandMs = 0U;

static std::atomic<bool> gAudioServerStatusDirty{true};
static bool gAudioServerStatusSnapshotValid = false;
static RadioStatusMsg gAudioServerLastStatusSnapshot{};
static uint8_t gAudioServerStatusSeq = 0U;
static uint32_t gAudioServerLastStatusAcceptedMs = 0U;
static uint32_t gAudioServerLastStatusAttemptMs = 0U;
static std::atomic<bool> gAudioServerStatusTxInFlight{false};

static void audio_server_espnow_recv_cb(const esp_now_recv_info_t* info,
                                        const uint8_t* data,
                                        int len) {
  if (!info || !data || len <= 0) return;

  if (len == (int)sizeof(WireEventMsg)) {
    if (!gAudioServerLegacyRxQueue) return;
    AudioServerLegacyRxItem item{};
    memcpy(item.mac, info->src_addr, sizeof(item.mac));
    memcpy(&item.msg, data, sizeof(item.msg));
    if (xQueueSend(gAudioServerLegacyRxQueue, &item, 0) == pdTRUE) {
      gAudioServerEspNowStats.rxLegacyQueued.fetch_add(1U, std::memory_order_relaxed);
    } else {
      gAudioServerEspNowStats.rxLegacyDropped.fetch_add(1U, std::memory_order_relaxed);
    }
    return;
  }

  if (len == (int)sizeof(CommandMsg)) {
    if (!gAudioServerCommandRxQueue) return;
    AudioServerCommandRxItem item{};
    memcpy(item.mac, info->src_addr, sizeof(item.mac));
    memcpy(&item.message, data, sizeof(item.message));
    if (xQueueSend(gAudioServerCommandRxQueue, &item, 0) == pdTRUE) {
      gAudioServerEspNowStats.rxCommandQueued.fetch_add(1U, std::memory_order_relaxed);
    } else {
      gAudioServerEspNowStats.rxCommandDropped.fetch_add(1U, std::memory_order_relaxed);
    }
    return;
  }

  if (len == (int)sizeof(LampsDoorsStatusMsg)) {
    gAudioServerEspNowStats.rxLampsDoorsStatusObserved.fetch_add(
        1U, std::memory_order_relaxed);
    return;
  }

  gAudioServerEspNowStats.rxBadLength.fetch_add(1U, std::memory_order_relaxed);
}

static void audio_server_espnow_record_send_result(esp_now_send_status_t status) {
  gAudioServerStatusTxInFlight.store(false, std::memory_order_release);
  if (status == ESP_NOW_SEND_SUCCESS) {
    gAudioServerEspNowStats.txStatusDelivered.fetch_add(1U, std::memory_order_relaxed);
  } else {
    gAudioServerEspNowStats.txStatusDeliveryFailed.fetch_add(1U, std::memory_order_relaxed);
    gAudioServerStatusDirty.store(true, std::memory_order_release);
  }
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void audio_server_espnow_send_cb(const wifi_tx_info_t*,
                                        esp_now_send_status_t status) {
  audio_server_espnow_record_send_result(status);
}
#else
static void audio_server_espnow_send_cb(const uint8_t*,
                                        esp_now_send_status_t status) {
  audio_server_espnow_record_send_result(status);
}
#endif

static void audio_server_espnow_cleanup_queues() {
  if (gAudioServerLegacyRxQueue) {
    vQueueDelete(gAudioServerLegacyRxQueue);
    gAudioServerLegacyRxQueue = nullptr;
  }
  if (gAudioServerCommandRxQueue) {
    vQueueDelete(gAudioServerCommandRxQueue);
    gAudioServerCommandRxQueue = nullptr;
  }
}

static bool audio_server_espnow_add_broadcast_peer() {
  if (esp_now_is_peer_exist(AUDIO_SERVER_BROADCAST_MAC)) return true;

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, AUDIO_SERVER_BROADCAST_MAC, 6U);
  peer.channel = AUDIO_SERVER_ESPNOW_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  const esp_err_t result = esp_now_add_peer(&peer);
  if (result != ESP_OK) {
    Serial.print("[ESPNOW] FAIL: add broadcast peer: ");
    Serial.println(esp_err_to_name(result));
    return false;
  }
  return true;
}

static bool audio_server_espnow_begin() {
  if (gAudioServerLegacyRxQueue || gAudioServerCommandRxQueue) return true;

  gAudioServerLegacyRxQueue = xQueueCreate(
      AUDIO_SERVER_LEGACY_RX_DEPTH, sizeof(AudioServerLegacyRxItem));
  if (!gAudioServerLegacyRxQueue) {
    Serial.println("[ESPNOW] FAIL: legacy RX queue creation");
    audio_server_espnow_cleanup_queues();
    return false;
  }

  gAudioServerCommandRxQueue = xQueueCreate(
      AUDIO_SERVER_COMMAND_RX_DEPTH, sizeof(AudioServerCommandRxItem));
  if (!gAudioServerCommandRxQueue) {
    Serial.println("[ESPNOW] FAIL: command RX queue creation");
    audio_server_espnow_cleanup_queues();
    return false;
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true, true);

  const esp_err_t channelResult = esp_wifi_set_channel(
      AUDIO_SERVER_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (channelResult != ESP_OK) {
    Serial.print("[ESPNOW] WARNING: set_channel failed: ");
    Serial.println(esp_err_to_name(channelResult));
  }

  const esp_err_t initResult = esp_now_init();
  if (initResult != ESP_OK) {
    Serial.print("[ESPNOW] FAIL: esp_now_init: ");
    Serial.println(esp_err_to_name(initResult));
    audio_server_espnow_cleanup_queues();
    return false;
  }

  if (esp_now_register_recv_cb(audio_server_espnow_recv_cb) != ESP_OK ||
      esp_now_register_send_cb(audio_server_espnow_send_cb) != ESP_OK ||
      !audio_server_espnow_add_broadcast_peer()) {
    Serial.println("[ESPNOW] FAIL: callback or peer registration");
    esp_now_deinit();
    audio_server_espnow_cleanup_queues();
    return false;
  }

  uint8_t mac[6] = {0};
  if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK) {
    char macText[18];
    snprintf(macText, sizeof(macText), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    Serial.print("[ESPNOW] Ready. Audio Server MAC: ");
    Serial.println(macText);
  } else {
    Serial.println("[ESPNOW] Ready. Audio Server MAC: <read failed>");
  }

  Serial.println("[ESPNOW] RX/TX enabled: legacy events, V2 commands and radio status.");
  return true;
}

static bool audio_server_espnow_take_legacy(AudioServerLegacyRxItem& item) {
  return gAudioServerLegacyRxQueue &&
         xQueueReceive(gAudioServerLegacyRxQueue, &item, 0) == pdTRUE;
}

static bool audio_server_espnow_take_command(AudioServerCommandRxItem& item) {
  return gAudioServerCommandRxQueue &&
         xQueueReceive(gAudioServerCommandRxQueue, &item, 0) == pdTRUE;
}

static bool audio_server_espnow_accept_command_seq(uint8_t seq) {
  const uint32_t now = millis();
  if (gAudioServerCommandHistoryCount > 0U &&
      (uint32_t)(now - gAudioServerLastAcceptedCommandMs) >= 5000UL) {
    gAudioServerCommandHistoryCount = 0U;
    gAudioServerCommandHistoryWrite = 0U;
  }

  for (uint8_t i = 0U; i < gAudioServerCommandHistoryCount; ++i) {
    if (gAudioServerCommandHistory[i] == seq) {
      gAudioServerEspNowStats.rxCommandDuplicate.fetch_add(1U, std::memory_order_relaxed);
      return false;
    }
  }

  gAudioServerCommandHistory[gAudioServerCommandHistoryWrite] = seq;
  gAudioServerCommandHistoryWrite =
      (uint8_t)((gAudioServerCommandHistoryWrite + 1U) % AUDIO_SERVER_COMMAND_HISTORY_SIZE);
  if (gAudioServerCommandHistoryCount < AUDIO_SERVER_COMMAND_HISTORY_SIZE) {
    ++gAudioServerCommandHistoryCount;
  }
  gAudioServerLastAcceptedCommandMs = now;
  gAudioServerEspNowStats.rxCommandAccepted.fetch_add(1U, std::memory_order_relaxed);
  return true;
}

static void audio_server_espnow_record_command_rejected() {
  gAudioServerEspNowStats.rxCommandRejected.fetch_add(1U, std::memory_order_relaxed);
}

static void audio_server_espnow_mark_status_dirty() {
  gAudioServerStatusDirty.store(true, std::memory_order_release);
}

static bool audio_server_espnow_status_payload_changed(const RadioStatusMsg& status) {
  RadioStatusMsg comparable = status;
  comparable.seq = 0U;
  RadioStatusMsg previous = gAudioServerLastStatusSnapshot;
  previous.seq = 0U;
  return !gAudioServerStatusSnapshotValid ||
         memcmp(&comparable, &previous, sizeof(RadioStatusMsg)) != 0;
}

static void audio_server_espnow_service_status(const RadioStatusMsg& snapshot) {
  const uint32_t now = millis();
  if (audio_server_espnow_status_payload_changed(snapshot)) {
    gAudioServerLastStatusSnapshot = snapshot;
    gAudioServerStatusSnapshotValid = true;
    gAudioServerStatusDirty.store(true, std::memory_order_release);
  }

  const bool heartbeatDue =
      (uint32_t)(now - gAudioServerLastStatusAcceptedMs) >=
      AUDIO_SERVER_STATUS_HEARTBEAT_MS;
  if (!gAudioServerStatusDirty.load(std::memory_order_acquire) && !heartbeatDue) return;
  if (gAudioServerStatusTxInFlight.load(std::memory_order_acquire)) return;
  if ((uint32_t)(now - gAudioServerLastStatusAttemptMs) <
      AUDIO_SERVER_STATUS_RETRY_MS) return;

  gAudioServerLastStatusAttemptMs = now;
  RadioStatusMsg packet = snapshot;
  packet.seq = gAudioServerStatusSeq;

  gAudioServerStatusTxInFlight.store(true, std::memory_order_release);
  const esp_err_t result = esp_now_send(
      AUDIO_SERVER_BROADCAST_MAC,
      reinterpret_cast<const uint8_t*>(&packet),
      sizeof(packet));

  if (result == ESP_OK) {
    ++gAudioServerStatusSeq;
    gAudioServerLastStatusAcceptedMs = now;
    gAudioServerStatusDirty.store(false, std::memory_order_release);
    gAudioServerEspNowStats.txStatusAccepted.fetch_add(1U, std::memory_order_relaxed);
  } else {
    gAudioServerStatusTxInFlight.store(false, std::memory_order_release);
    gAudioServerStatusDirty.store(true, std::memory_order_release);
    gAudioServerEspNowStats.txStatusApiFailed.fetch_add(1U, std::memory_order_relaxed);
  }
}

static const AudioServerEspNowStats& audio_server_espnow_stats() {
  return gAudioServerEspNowStats;
}

#endif // AUDIO_SERVER_ESPNOW_LINK_H
