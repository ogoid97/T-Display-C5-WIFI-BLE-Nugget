#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "esp_err.h"

typedef struct {
    uint32_t devices_found;        /* Total unique BLE devices discovered */
    uint32_t advertisements_rx;    /* Total BLE advertisement frames received */
    uint32_t scan_requests_rx;     /* Reused for DUCKIE COUNT (detected attacks) */
    uint32_t scan_responses_rx;    /* Total BLE scan response frames received */
    uint32_t connect_requests_rx;  /* Total BLE connect request frames received */
    uint32_t connection_events_rx; /* Total BLE connection event frames received */
    int8_t strongest_rssi;         /* Strongest BLE signal in dBm */
    uint8_t channel;               /* Current BLE channel (37-39) */
    uint32_t ad_rate_per_sec;      /* Current advertisement rate (ads/sec) */
    bool has_signal;               /* Whether BLE signal was detected */
    bool monitor_ready;            /* Whether BLE monitor is initialized */
    bool ad_flood_detected;        /* Whether advertisement flood detected */
} ble_monitor_stats_t;

esp_err_t ble_monitor_start(void);
void ble_monitor_get_stats(ble_monitor_stats_t *stats);
void ble_monitor_stop(void);
