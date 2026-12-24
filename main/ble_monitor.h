#ifndef BLE_MONITOR_H
#define BLE_MONITOR_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Snapshot of the passive BLE monitor metrics consumed by the LCD UI. */
typedef struct {
    uint32_t devices_found;
    uint32_t advertisements_rx;
    int8_t strongest_rssi;
    bool has_signal;
    bool monitor_ready;

    uint32_t duckies_detected;
    uint32_t ad_rate_per_sec;
    bool ad_flood_detected;
    uint32_t sus_proximity;

    /* Reserved for a future active-mode implementation.
       These remain unavailable while the scanner is passive. */
    uint32_t connection_attempts;
    bool connection_attempts_available;
} ble_monitor_stats_t;

esp_err_t ble_monitor_start(void);
void ble_monitor_get_stats(ble_monitor_stats_t *stats);
void ble_monitor_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* BLE_MONITOR_H */
