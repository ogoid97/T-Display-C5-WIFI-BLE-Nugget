#include "ble_monitor.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdint.h>

static const char *TAG = "BLE_MONITOR";

#ifdef CONFIG_BT_ENABLED

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"

#define MAX_TRACKED_DEVICES 100
#define DUCKIE_DETECTION_WINDOW_MS 5000      /* 5 second window for pattern detection */
#define DUCKIE_ADV_THRESHOLD 50              /* >50 ads in 5s from same device = suspicious */
#define DUCKIE_MAC_CHANGE_THRESHOLD 10       /* >10 MAC changes in short time = suspicious */
#define DUCKIE_FAST_CONNECT_THRESHOLD 20     /* >20 connection attempts = suspicious */
#define DEVICE_TIMEOUT_MS 30000              /* Device removed if not seen in 30s */

typedef struct {
    uint8_t addr[6];
    int8_t rssi;
    uint32_t last_seen_ms;
    uint32_t ad_count;                       /* Ads seen from this MAC in current window */
    uint32_t ad_window_start_ms;             /* When did we start counting ads */
    uint32_t connection_attempts;            /* Number of connection attempts */
    uint32_t last_connection_attempt_ms;
    bool is_duckie;                          /* Flagged as suspicious */
} ble_device_t;

typedef struct {
    uint32_t advertisements_rx;
    uint32_t nearby_devices;
    uint32_t duckies_detected;               /* Number of suspected Duckies */
    int8_t strongest_rssi;
    bool has_signal;
    bool monitor_ready;
    
    /* Advertisement rate tracking */
    uint32_t last_rate_check_ms;             /* Last time we checked rate */
    uint32_t ads_at_last_check;              /* Ad count at last check */
    uint32_t current_ad_rate;                /* Ads per second */
    bool ad_flood_detected;                  /* True if rate > threshold */
    
    ble_device_t devices[MAX_TRACKED_DEVICES];
    uint32_t device_count;
} ble_stats_t;

#define AD_RATE_CHECK_INTERVAL_MS 2000       /* Check rate every 2 seconds */
#define AD_FLOOD_THRESHOLD 25                /* >25 ads/sec = potential flood */

static ble_stats_t ble_stats = {0};
static bool ble_initialized = false;

/* BLE Duckie detection helper - check for suspicious patterns */
static bool check_duckie_patterns(ble_device_t *device)
{
    uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
    
    /* Pattern 1: Rapid advertisement spam from single MAC */
    uint32_t ad_window_elapsed = now - device->ad_window_start_ms;
    if (ad_window_elapsed < DUCKIE_DETECTION_WINDOW_MS && device->ad_count > DUCKIE_ADV_THRESHOLD) {
        ESP_LOGW(TAG, "DUCKIE DETECTED: Device ""%02X:%02X:%02X:%02X:%02X:%02X"" sent %lu ads in %lu ms",
            device->addr[0], device->addr[1], device->addr[2],
            device->addr[3], device->addr[4], device->addr[5],
            device->ad_count, ad_window_elapsed);
        return true;
    }
    
    /* Pattern 2: Rapid connection attempts */
    uint32_t conn_window = now - device->last_connection_attempt_ms;
    if (conn_window < DUCKIE_DETECTION_WINDOW_MS && device->connection_attempts > DUCKIE_FAST_CONNECT_THRESHOLD) {
        ESP_LOGW(TAG, "DUCKIE DETECTED: Device ""%02X:%02X:%02X:%02X:%02X:%02X"" attempted %lu connections",
            device->addr[0], device->addr[1], device->addr[2],
            device->addr[3], device->addr[4], device->addr[5],
            device->connection_attempts);
        return true;
    }
    
    /* Pattern 3: Very high RSSI (suspicious proximity/constant signal) */
    if (device->rssi > -30) {  /* -30 dBm is extremely close, likely spoofed/attack */
        ESP_LOGW(TAG, "DUCKIE DETECTED: Device ""%02X:%02X:%02X:%02X:%02X:%02X"" with unrealistic RSSI: %d dBm",
            device->addr[0], device->addr[1], device->addr[2],
            device->addr[3], device->addr[4], device->addr[5],
            device->rssi);
        return true;
    }
    
    return false;
}

/* Update advertisement rate and detect floods */
static void update_ad_rate(void)
{
    uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
    
    /* Initialize on first call */
    if (ble_stats.last_rate_check_ms == 0) {
        ble_stats.last_rate_check_ms = now;
        ble_stats.ads_at_last_check = ble_stats.advertisements_rx;
        return;
    }
    
    /* Check if interval has passed */
    uint32_t elapsed = now - ble_stats.last_rate_check_ms;
    if (elapsed >= AD_RATE_CHECK_INTERVAL_MS) {
        uint32_t ads_since_last = ble_stats.advertisements_rx - ble_stats.ads_at_last_check;
        
        /* Calculate rate: ads per second */
        ble_stats.current_ad_rate = (ads_since_last * 1000) / elapsed;
        
        /* Check for flood condition */
        ble_stats.ad_flood_detected = (ble_stats.current_ad_rate > AD_FLOOD_THRESHOLD);
        
        if (ble_stats.ad_flood_detected) {
            ESP_LOGW(TAG, "⚠️ AD FLOOD DETECTED: %lu ads/sec (threshold: %d)",
                ble_stats.current_ad_rate, AD_FLOOD_THRESHOLD);
        }
        
        /* Reset counters */
        ble_stats.last_rate_check_ms = now;
        ble_stats.ads_at_last_check = ble_stats.advertisements_rx;
    }
}

/* Update or create device tracking entry */
static void update_device(uint8_t *addr, int8_t rssi, bool is_connection_event)
{
    uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
    
    /* Check if device already tracked */
    for (uint32_t i = 0; i < ble_stats.device_count; i++) {
        if (memcmp(ble_stats.devices[i].addr, addr, 6) == 0) {
            ble_device_t *device = &ble_stats.devices[i];
            device->last_seen_ms = now;
            device->rssi = rssi;
            
            /* Update advertisement count */
            if (!is_connection_event) {
                uint32_t ad_window_elapsed = now - device->ad_window_start_ms;
                
                /* Reset window if expired */
                if (ad_window_elapsed >= DUCKIE_DETECTION_WINDOW_MS) {
                    device->ad_count = 1;
                    device->ad_window_start_ms = now;
                } else {
                    device->ad_count++;
                }
            } else {
                /* Connection attempt */
                device->connection_attempts++;
                device->last_connection_attempt_ms = now;
            }
            
            /* Update strongest RSSI */
            if (rssi > ble_stats.strongest_rssi) {
                ble_stats.strongest_rssi = rssi;
            }
            
            /* Check for Duckie patterns */
            if (!device->is_duckie && check_duckie_patterns(device)) {
                device->is_duckie = true;
                ble_stats.duckies_detected++;
            }
            
            return;
        }
    }
    
    /* New device - add if space available */
    if (ble_stats.device_count < MAX_TRACKED_DEVICES) {
        ble_device_t *device = &ble_stats.devices[ble_stats.device_count];
        
        memcpy(device->addr, addr, 6);
        device->rssi = rssi;
        device->last_seen_ms = now;
        device->ad_count = 1;
        device->ad_window_start_ms = now;
        device->connection_attempts = 0;
        device->last_connection_attempt_ms = 0;
        device->is_duckie = false;
        
        ble_stats.device_count++;
        ble_stats.nearby_devices = ble_stats.device_count;
        
        if (rssi > ble_stats.strongest_rssi) {
            ble_stats.strongest_rssi = rssi;
        }
        
        /* Check for Duckie patterns on new device */
        if (check_duckie_patterns(device)) {
            device->is_duckie = true;
            ble_stats.duckies_detected++;
        }
        
        ESP_LOGD(TAG, "New BLE device: ""%02X:%02X:%02X:%02X:%02X:%02X"" RSSI:%d",
            addr[0], addr[1], addr[2], addr[3], addr[4], addr[5], rssi);
    }
}

/* Clean up old devices that haven't been seen recently */
static void cleanup_stale_devices(void)
{
    uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
    
    for (uint32_t i = 0; i < ble_stats.device_count; i++) {
        uint32_t age = now - ble_stats.devices[i].last_seen_ms;
        
        if (age > DEVICE_TIMEOUT_MS) {
            /* Remove this device by shifting array */
            if (ble_stats.devices[i].is_duckie) {
                ble_stats.duckies_detected--;
            }
            
            if (i < ble_stats.device_count - 1) {
                memmove(&ble_stats.devices[i], &ble_stats.devices[i + 1],
                    (ble_stats.device_count - i - 1) * sizeof(ble_device_t));
            }
            ble_stats.device_count--;
            i--;  /* Recheck this index since we shifted */
        }
    }
    
    ble_stats.nearby_devices = ble_stats.device_count;
}

static void gap_callback(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_EXT_ADV_REPORT_EVT: {
        /* Extended advertisement report from BLE 5.0 scanner */
        ble_stats.advertisements_rx++;
        ble_stats.has_signal = true;
        
        /* Check advertisement rate */
        update_ad_rate();
        
        ESP_LOGI(TAG, "BLE AD RX: MAC=""%02X:%02X:%02X:%02X:%02X:%02X"" RSSI=%d",
            param->ext_adv_report.params.addr[0],
            param->ext_adv_report.params.addr[1],
            param->ext_adv_report.params.addr[2],
            param->ext_adv_report.params.addr[3],
            param->ext_adv_report.params.addr[4],
            param->ext_adv_report.params.addr[5],
            param->ext_adv_report.params.rssi);
        
        /* Track device */
        update_device(param->ext_adv_report.params.addr, param->ext_adv_report.params.rssi, false);
        break;
    }
    
    case ESP_GAP_BLE_SCAN_RESULT_EVT: {
        /* Legacy scan result - for backwards compatibility */
        if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_RES_EVT) {
            /* Received BLE advertisement */
            ble_stats.advertisements_rx++;
            ble_stats.has_signal = true;
            
            ESP_LOGI(TAG, "BLE AD RX (legacy): MAC=""%02X:%02X:%02X:%02X:%02X:%02X"" RSSI=%d",
                param->scan_rst.bda[0], param->scan_rst.bda[1], param->scan_rst.bda[2],
                param->scan_rst.bda[3], param->scan_rst.bda[4], param->scan_rst.bda[5],
                param->scan_rst.rssi);
            
            /* Track device */
            update_device(param->scan_rst.bda, param->scan_rst.rssi, false);
            
        } else if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_CMPL_EVT) {
            /* Scan cycle complete - cleanup stale devices */
            ESP_LOGI(TAG, "Scan cycle completed");
            cleanup_stale_devices();
            
            ESP_LOGI(TAG, "BLE SCAN CYCLE: ADs:%lu, Devices:%lu, DUCKIES:%lu",
                ble_stats.advertisements_rx, ble_stats.nearby_devices, ble_stats.duckies_detected);
        }
        break;
    }
    
    case ESP_GAP_BLE_EXT_SCAN_START_COMPLETE_EVT:
        ESP_LOGI(TAG, "BLE extended scan started - GAP callback");
        break;
    
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
        ESP_LOGI(TAG, "BLE scan parameters set - GAP callback");
        break;
        
    case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
        ESP_LOGI(TAG, "BLE scan started - GAP callback");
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

    ESP_LOGI(TAG, "Starting BLE DUCKIE DETECTOR...");

    /* Initialize BT controller with default settings */
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();

    esp_err_t ret = esp_bt_controller_init(&bt_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BT controller init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BT controller enable failed: %s", esp_err_to_name(ret));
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

    /* Register GAP callback */
    ret = esp_ble_gap_register_callback(gap_callback);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GAP callback registration failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Use extended scan parameters on ESP32-C5 */
    esp_ble_ext_scan_params_t scan_params = {
        .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
        .filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
        .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
        .cfg_mask = ESP_BLE_GAP_EXT_SCAN_CFG_UNCODE_MASK,
        .uncoded_cfg = {
            .scan_type = BLE_SCAN_TYPE_PASSIVE,
            .scan_interval = 0x50,  /* 80ms */
            .scan_window = 0x30,    /* 48ms */
        },
    };

    ret = esp_ble_gap_set_ext_scan_params(&scan_params);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set ext scan params: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "Scan parameters set successfully");

    /* Start scanning - 0 duration means continuous scanning */
    ret = esp_ble_gap_start_ext_scan(0, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start BLE scanning: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "BLE scan started successfully");

    ble_initialized = true;
    ble_stats.monitor_ready = true;
    ble_stats.strongest_rssi = -127;  /* Initialize to minimum RSSI */
    ble_stats.device_count = 0;
    ble_stats.nearby_devices = 0;
    ble_stats.duckies_detected = 0;
    ble_stats.advertisements_rx = 0;

    ESP_LOGI(TAG, "BLE DUCKIE DETECTOR started successfully!");
    return ESP_OK;
}

#else /* CONFIG_BT_ENABLED not set */

esp_err_t ble_monitor_start(void)
{
    ESP_LOGI(TAG, "BLE support disabled in configuration");
    return ESP_OK;
}

#endif /* CONFIG_BT_ENABLED */

void ble_monitor_get_stats(ble_monitor_stats_t *stats)
{
    if (!stats) {
        return;
    }

#ifdef CONFIG_BT_ENABLED
    stats->devices_found = ble_stats.nearby_devices;
    stats->advertisements_rx = ble_stats.advertisements_rx;
    stats->strongest_rssi = (ble_stats.strongest_rssi == -127) ? 0 : ble_stats.strongest_rssi;
    stats->has_signal = ble_stats.has_signal;
    stats->monitor_ready = ble_stats.monitor_ready;
    
    /* Duckie counter */
    stats->scan_requests_rx = ble_stats.duckies_detected;
    
    /* Advertisement rate and flood detection */
    stats->ad_rate_per_sec = ble_stats.current_ad_rate;
    stats->ad_flood_detected = ble_stats.ad_flood_detected;
    
    static uint32_t last_log_ms = 0;
    uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if (now_ms - last_log_ms > 5000) {
        last_log_ms = now_ms;
        ESP_LOGI(TAG, "BLE STATS: ADs=%lu Rate=%lu/sec Devices=%lu Duckies=%lu RSSI=%d %s",
            ble_stats.advertisements_rx, ble_stats.current_ad_rate,
            ble_stats.nearby_devices, ble_stats.duckies_detected, 
            ble_stats.strongest_rssi,
            ble_stats.ad_flood_detected ? "🔴 FLOOD!" : "");
    }
#else
    stats->devices_found = 0;
    stats->advertisements_rx = 0;
    stats->strongest_rssi = 0;
    stats->has_signal = false;
    stats->monitor_ready = false;
    stats->scan_requests_rx = 0;
    stats->ad_rate_per_sec = 0;
    stats->ad_flood_detected = false;
#endif
}

void ble_monitor_stop(void)
{
#ifdef CONFIG_BT_ENABLED
    if (ble_initialized) {
        esp_ble_gap_stop_ext_scan();
        esp_bluedroid_disable();
        esp_bluedroid_deinit();
        esp_bt_controller_disable();
        ble_initialized = false;
        ble_stats.monitor_ready = false;
        ESP_LOGI(TAG, "BLE monitor stopped");
    }
#endif
}
