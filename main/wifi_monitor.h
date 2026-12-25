#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    uint32_t ap_count;
    uint32_t beacon_count;
    uint32_t probe_requests;
    uint32_t probe_responses;
    uint32_t association_frames;
    uint32_t authentication_frames;
    uint32_t deauthentication_frames;
    uint32_t disassociation_frames;
    uint32_t action_frames;
    uint32_t other_management_frames;
    uint32_t rx_count;
    uint32_t management_frames;
    uint32_t mgmt_per_sec;
    uint32_t retry_frames;
    uint32_t frames_24ghz;
    uint32_t frames_5ghz;
    uint32_t rejected_frames;
    uint32_t ap_queue_drops;
    int8_t strongest_rssi;
    uint8_t channel;
    bool band_5ghz;
    bool has_signal;
    bool monitor_ready;
} wifi_monitor_stats_t;

esp_err_t wifi_monitor_start(void);
void wifi_monitor_get_stats(wifi_monitor_stats_t *stats);
void wifi_monitor_stop(void);
