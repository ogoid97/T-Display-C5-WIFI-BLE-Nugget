#include "ble_monitor.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"

#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef CONFIG_BT_ENABLED

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"

#define MAX_TRACKED_DEVICES          100
#define DUCKIE_DETECTION_WINDOW_MS    5000U
#define DUCKIE_ADV_THRESHOLD          50U
#define DUCKIE_FAST_CONNECT_THRESHOLD 20U
#define DEVICE_TIMEOUT_MS             30000U
#define AD_RATE_CHECK_INTERVAL_MS     2000U
#define AD_FLOOD_THRESHOLD            25U
#define SUSPECT_PROXIMITY_RSSI        (-30)

static const char *TAG = "BLE_MONITOR";

typedef struct {
    uint8_t addr[6];
    int8_t rssi;
    uint32_t last_seen_ms;
    uint32_t ad_count;
    uint32_t ad_window_start_ms;
    uint32_t connection_attempts;          /* Reserved; not populated in passive mode. */
    uint32_t last_connection_attempt_ms;
    bool is_duckie;
} ble_device_t;

typedef struct {
    uint32_t advertisements_rx;
    uint32_t nearby_devices;
    uint32_t duckies_detected;
    int8_t strongest_rssi;
    bool has_signal;
    bool monitor_ready;

    uint32_t last_rate_check_ms;
    uint32_t ads_at_last_check;
    uint32_t current_ad_rate;
    bool rate_clock_started;
    bool ad_flood_detected;

    ble_device_t devices[MAX_TRACKED_DEVICES];
    uint32_t device_count;
} ble_internal_stats_t;

static ble_internal_stats_t ble_stats;
static bool ble_initialized;
static portMUX_TYPE ble_stats_mux = portMUX_INITIALIZER_UNLOCKED;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* Called with ble_stats_mux held. */
static bool check_duckie_patterns(const ble_device_t *device, uint32_t now)
{
    const uint32_t ad_window_elapsed = now - device->ad_window_start_ms;

    /* Pattern 1: unusually frequent advertisements from one address. */
    if (ad_window_elapsed < DUCKIE_DETECTION_WINDOW_MS &&
        device->ad_count > DUCKIE_ADV_THRESHOLD) {
        return true;
    }

    /* Pattern 2 is retained for a future active-mode implementation.
       Passive scanning does not populate connection_attempts. */
    const uint32_t conn_window = now - device->last_connection_attempt_ms;
    if (device->connection_attempts > DUCKIE_FAST_CONNECT_THRESHOLD &&
        conn_window < DUCKIE_DETECTION_WINDOW_MS) {
        return true;
    }

    /* Pattern 3: exceptionally strong signal; this is a proximity heuristic,
       not proof that a device is malicious. */
    return device->rssi > SUSPECT_PROXIMITY_RSSI;
}

/* Called with ble_stats_mux held. */
static void update_ad_rate(uint32_t now)
{
    if (!ble_stats.rate_clock_started) {
        ble_stats.last_rate_check_ms = now;
        ble_stats.ads_at_last_check = ble_stats.advertisements_rx;
        ble_stats.current_ad_rate = 0;
        ble_stats.ad_flood_detected = false;
        ble_stats.rate_clock_started = true;
        return;
    }

    const uint32_t elapsed = now - ble_stats.last_rate_check_ms;
    if (elapsed < AD_RATE_CHECK_INTERVAL_MS) {
        return;
    }

    const uint32_t ads_since_last =
        ble_stats.advertisements_rx - ble_stats.ads_at_last_check;
    ble_stats.current_ad_rate =
        (uint32_t)(((uint64_t)ads_since_last * 1000ULL) / elapsed);
    ble_stats.ad_flood_detected =
        (ble_stats.current_ad_rate > AD_FLOOD_THRESHOLD);

    ble_stats.last_rate_check_ms = now;
    ble_stats.ads_at_last_check = ble_stats.advertisements_rx;
}

/* Called with ble_stats_mux held. */
static void update_device(const uint8_t *addr, int8_t rssi,
                          bool is_connection_event, uint32_t now)
{
    for (uint32_t i = 0; i < ble_stats.device_count; ++i) {
        ble_device_t *device = &ble_stats.devices[i];
        if (memcmp(device->addr, addr, 6) != 0) {
            continue;
        }

        device->last_seen_ms = now;
        device->rssi = rssi;

        if (!is_connection_event) {
            const uint32_t window_age = now - device->ad_window_start_ms;
            if (window_age >= DUCKIE_DETECTION_WINDOW_MS) {
                device->ad_count = 1;
                device->ad_window_start_ms = now;
            } else {
                device->ad_count++;
            }
        } else {
            device->connection_attempts++;
            device->last_connection_attempt_ms = now;
        }

        if (rssi > ble_stats.strongest_rssi) {
            ble_stats.strongest_rssi = rssi;
        }

        if (!device->is_duckie && check_duckie_patterns(device, now)) {
            device->is_duckie = true;
            ble_stats.duckies_detected++;
        }
        return;
    }

    if (ble_stats.device_count >= MAX_TRACKED_DEVICES) {
        return;
    }

    ble_device_t *device = &ble_stats.devices[ble_stats.device_count];
    memset(device, 0, sizeof(*device));
    memcpy(device->addr, addr, 6);
    device->rssi = rssi;
    device->last_seen_ms = now;
    device->ad_count = is_connection_event ? 0U : 1U;
    device->ad_window_start_ms = now;
    device->connection_attempts = is_connection_event ? 1U : 0U;
    device->last_connection_attempt_ms = is_connection_event ? now : 0U;

    ble_stats.device_count++;
    ble_stats.nearby_devices = ble_stats.device_count;

    if (rssi > ble_stats.strongest_rssi) {
        ble_stats.strongest_rssi = rssi;
    }

    if (check_duckie_patterns(device, now)) {
        device->is_duckie = true;
        ble_stats.duckies_detected++;
    }
}

/* Called with ble_stats_mux held. */
static void cleanup_stale_devices(uint32_t now)
{
    uint32_t i = 0;
    while (i < ble_stats.device_count) {
        ble_device_t *device = &ble_stats.devices[i];
        if ((uint32_t)(now - device->last_seen_ms) <= DEVICE_TIMEOUT_MS) {
            ++i;
            continue;
        }

        if (device->is_duckie && ble_stats.duckies_detected > 0) {
            ble_stats.duckies_detected--;
        }

        if (i + 1U < ble_stats.device_count) {
            memmove(&ble_stats.devices[i], &ble_stats.devices[i + 1U],
                    (ble_stats.device_count - i - 1U) * sizeof(ble_device_t));
        }
        ble_stats.device_count--;
    }

    ble_stats.nearby_devices = ble_stats.device_count;
    ble_stats.strongest_rssi = -127;
    ble_stats.has_signal = (ble_stats.device_count > 0U);

    for (i = 0; i < ble_stats.device_count; ++i) {
        if (ble_stats.devices[i].rssi > ble_stats.strongest_rssi) {
            ble_stats.strongest_rssi = ble_stats.devices[i].rssi;
        }
    }
}

/* Count live tracked devices above the proximity heuristic threshold.
   Called with ble_stats_mux held. */
static uint32_t count_suspect_proximity(void)
{
    uint32_t count = 0;
    for (uint32_t i = 0; i < ble_stats.device_count; ++i) {
        if (ble_stats.devices[i].rssi > SUSPECT_PROXIMITY_RSSI) {
            count++;
        }
    }
    return count;
}

static void gap_callback(esp_gap_ble_cb_event_t event,
                         esp_ble_gap_cb_param_t *param)
{
    if (param == NULL) {
        return;
    }

    switch (event) {
    case ESP_GAP_BLE_SET_EXT_SCAN_PARAMS_COMPLETE_EVT:
        if (param->set_ext_scan_params.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(TAG, "Setting passive extended scan parameters failed: %d",
                     param->set_ext_scan_params.status);
            break;
        }

        /* Start only after the asynchronous parameter-set completion event. */
        {
            const esp_err_t err = esp_ble_gap_start_ext_scan(0, 0);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Starting passive extended scan failed: %s",
                         esp_err_to_name(err));
            }
        }
        break;

    case ESP_GAP_BLE_EXT_SCAN_START_COMPLETE_EVT:
        portENTER_CRITICAL(&ble_stats_mux);
        ble_stats.monitor_ready =
            (param->ext_scan_start.status == ESP_BT_STATUS_SUCCESS);
        portEXIT_CRITICAL(&ble_stats_mux);

        if (param->ext_scan_start.status == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Passive BLE extended scan started");
        } else {
            ESP_LOGE(TAG, "Passive BLE extended scan start failed: %d",
                     param->ext_scan_start.status);
        }
        break;

    case ESP_GAP_BLE_EXT_ADV_REPORT_EVT: {
        const uint32_t now = now_ms();
        portENTER_CRITICAL(&ble_stats_mux);
        ble_stats.advertisements_rx++;
        update_ad_rate(now);
        update_device(param->ext_adv_report.params.addr,
                      param->ext_adv_report.params.rssi, false, now);
        cleanup_stale_devices(now);
        portEXIT_CRITICAL(&ble_stats_mux);
        break;
    }

    case ESP_GAP_BLE_SCAN_RESULT_EVT:
        /* Legacy reports are retained as a fallback for stacks that emit them. */
        if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_RES_EVT) {
            const uint32_t now = now_ms();
            portENTER_CRITICAL(&ble_stats_mux);
            ble_stats.advertisements_rx++;
            update_ad_rate(now);
            update_device(param->scan_rst.bda, param->scan_rst.rssi, false, now);
            cleanup_stale_devices(now);
            portEXIT_CRITICAL(&ble_stats_mux);
        } else if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_CMPL_EVT) {
            const uint32_t now = now_ms();
            portENTER_CRITICAL(&ble_stats_mux);
            cleanup_stale_devices(now);
            portEXIT_CRITICAL(&ble_stats_mux);
        }
        break;

    case ESP_GAP_BLE_EXT_SCAN_STOP_COMPLETE_EVT:
        portENTER_CRITICAL(&ble_stats_mux);
        ble_stats.monitor_ready = false;
        portEXIT_CRITICAL(&ble_stats_mux);
        break;

    default:
        break;
    }
}

esp_err_t ble_monitor_start(void)
{
    if (ble_initialized) {
        return ESP_OK;
    }

    portENTER_CRITICAL(&ble_stats_mux);
    memset(&ble_stats, 0, sizeof(ble_stats));
    ble_stats.strongest_rssi = -127;
    portEXIT_CRITICAL(&ble_stats_mux);

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_err_t ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Bluetooth controller init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Bluetooth controller enable failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Bluedroid init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Bluedroid enable failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_ble_gap_register_callback(gap_callback);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GAP callback registration failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Passive scanning only: the scanner does not send scan requests. */
    const esp_ble_ext_scan_params_t scan_params = {
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
        .cfg_mask = ESP_BLE_GAP_EXT_SCAN_CFG_UNCODE_MASK,
        .uncoded_cfg = {
            .scan_type = BLE_SCAN_TYPE_PASSIVE,
            .scan_interval = 0x50,  /* 80 ms */
            .scan_window = 0x30,    /* 48 ms */
        },
    };

    ret = esp_ble_gap_set_ext_scan_params(&scan_params);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Setting extended scan parameters failed: %s",
                 esp_err_to_name(ret));
        return ret;
    }

    ble_initialized = true;
    ESP_LOGI(TAG, "BLE monitor initialized; waiting for passive scan start");
    return ESP_OK;
}

void ble_monitor_get_stats(ble_monitor_stats_t *stats)
{
    if (stats == NULL) {
        return;
    }

    memset(stats, 0, sizeof(*stats));

    const uint32_t now = now_ms();
    portENTER_CRITICAL(&ble_stats_mux);
    cleanup_stale_devices(now);
    update_ad_rate(now);

    stats->devices_found = ble_stats.nearby_devices;
    stats->advertisements_rx = ble_stats.advertisements_rx;
    stats->strongest_rssi = ble_stats.has_signal ? ble_stats.strongest_rssi : 0;
    stats->has_signal = ble_stats.has_signal;
    stats->monitor_ready = ble_stats.monitor_ready;
    stats->duckies_detected = ble_stats.duckies_detected;
    stats->ad_rate_per_sec = ble_stats.current_ad_rate;
    stats->ad_flood_detected = ble_stats.ad_flood_detected;
    stats->sus_proximity = count_suspect_proximity();

    /* Deliberately unavailable in passive mode; do not report a fake zero. */
    stats->connection_attempts = 0;
    stats->connection_attempts_available = false;
    portEXIT_CRITICAL(&ble_stats_mux);
}

void ble_monitor_stop(void)
{
    if (!ble_initialized) {
        return;
    }

    (void)esp_ble_gap_stop_ext_scan();
    (void)esp_bluedroid_disable();
    (void)esp_bluedroid_deinit();
    (void)esp_bt_controller_disable();
    (void)esp_bt_controller_deinit();

    portENTER_CRITICAL(&ble_stats_mux);
    ble_stats.monitor_ready = false;
    portEXIT_CRITICAL(&ble_stats_mux);
    ble_initialized = false;
}

#else /* CONFIG_BT_ENABLED not set */

esp_err_t ble_monitor_start(void)
{
    return ESP_OK;
}

void ble_monitor_get_stats(ble_monitor_stats_t *stats)
{
    if (stats != NULL) {
        memset(stats, 0, sizeof(*stats));
    }
}

void ble_monitor_stop(void)
{
}

#endif /* CONFIG_BT_ENABLED */
