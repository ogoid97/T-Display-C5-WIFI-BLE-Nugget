#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "wifi_monitor.h"

#define EVENT_QUEUE_LENGTH    16
#define MAX_TRACKED_APS       100
#define CHANNEL_DWELL_MS 300

typedef struct {
    uint8_t bssid[6];
} management_event_t;

static QueueHandle_t management_queue;
static wifi_monitor_stats_t monitor_stats;
static portMUX_TYPE stats_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t rate_start_us;
static uint32_t rate_start_count;

/* Only BSSID deduplication needs a worker. Queue pressure and the
 * 100-entry tracking limit must never suppress frame counters. */
static void monitor_task(void *argument)
{
    (void)argument;
    static management_event_t aps[MAX_TRACKED_APS];
    size_t used = 0;
    management_event_t event;
    while (true) {
        if (xQueueReceive(management_queue, &event, portMAX_DELAY) != pdTRUE)
            continue;
        if (used == MAX_TRACKED_APS) continue;
        size_t i = 0;
        while (i < used && memcmp(aps[i].bssid, event.bssid, 6) != 0) ++i;
        if (i == used) {
            aps[used++] = event;
            portENTER_CRITICAL(&stats_mux);
            monitor_stats.ap_count = used;
            portEXIT_CRITICAL(&stats_mux);
        }
    }
}

/* Called with stats_mux held. Each accepted frame has one subtype.
 * Band and retry counts are independent breakdowns of the same total. */
static void count_subtype(uint8_t subtype)
{
    switch (subtype) {
    case 0x80: monitor_stats.beacon_count++; break;
    case 0x40: monitor_stats.probe_requests++; break;
    case 0x50: monitor_stats.probe_responses++; break;
    case 0x00: case 0x10: case 0x20: case 0x30:
        monitor_stats.association_frames++; break;
    case 0xB0: monitor_stats.authentication_frames++; break;
    case 0xC0: monitor_stats.deauthentication_frames++; break;
    case 0xA0: monitor_stats.disassociation_frames++; break;
    case 0xD0: case 0xE0: monitor_stats.action_frames++; break;
    default: monitor_stats.other_management_frames++; break;
    }
}

static void promiscuous_rx(void *buffer, wifi_promiscuous_pkt_type_t type)
{
    if (type != WIFI_PKT_MGMT) return;
    const wifi_promiscuous_pkt_t *packet = buffer;
    /* sig_len includes four FCS bytes. Only read the MAC header. */
    const unsigned len = packet ? packet->rx_ctrl.sig_len : 0;
    const uint8_t *frame = packet ? packet->payload : NULL;
    const bool header_ok = len >= 28 && len <= 2504 && !(frame[0] & 0x0F);
    const uint8_t subtype = header_ok ? frame[0] : 0;
    const bool advert = subtype == 0x80 || subtype == 0x50;

    portENTER_CRITICAL(&stats_mux);
    monitor_stats.rx_count++;
    if (!header_ok || (advert && len < 40)) {
        monitor_stats.rejected_frames++;
        portEXIT_CRITICAL(&stats_mux);
        return;
    }

    monitor_stats.management_frames++;
    count_subtype(subtype);
    if (frame[1] & 0x08) monitor_stats.retry_frames++;
    const unsigned channel = packet->rx_ctrl.channel;
    if (channel >= 36) monitor_stats.frames_5ghz++;
    else if (channel >= 1 && channel <= 14) monitor_stats.frames_24ghz++;

    if (advert && (!monitor_stats.has_signal ||
                   packet->rx_ctrl.rssi > monitor_stats.strongest_rssi)) {
        monitor_stats.strongest_rssi = packet->rx_ctrl.rssi;
        monitor_stats.has_signal = true;
    }
    const bool track = advert && monitor_stats.ap_count < MAX_TRACKED_APS;
    portEXIT_CRITICAL(&stats_mux);

    if (track) {
        management_event_t event;
        memcpy(event.bssid, frame + 16, sizeof(event.bssid));
        if (xQueueSend(management_queue, &event, 0) != pdTRUE) {
            portENTER_CRITICAL(&stats_mux);
            monitor_stats.ap_queue_drops++;
            portEXIT_CRITICAL(&stats_mux);
        }
    }
}

/*
 * Passive channel plan for Portugal.
 * The ESP-IDF regulatory configuration remains authoritative.
 * DFS channels are receive-only: this firmware does not transmit.
 */
static const uint8_t monitor_channels[] = {
    /* 2.4 GHz */
    //1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
    1, 2, 3, 4, 5, 6,
    //1,

    /* 5 GHz: lower and DFS channel blocks */
    //36, 40, 44, 48,
    //52, 56, 60, 64,
    //100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140
    100, 104, 108, 132

    //56, 132, 
    //108
};

static void channel_hopper_task(void *argument)
{
    (void)argument;

    const size_t channel_count =
        sizeof(monitor_channels) / sizeof(monitor_channels[0]);

    size_t index = 0;

    while (true) {
        const uint8_t channel = monitor_channels[index];

        esp_err_t err = esp_wifi_set_channel(
            channel,
            WIFI_SECOND_CHAN_NONE
        );

        if (err == ESP_OK) {
            portENTER_CRITICAL(&stats_mux);
            monitor_stats.channel = channel;
            monitor_stats.band_5ghz = (channel >= 36);
            portEXIT_CRITICAL(&stats_mux);

        } 

        index++;
        if (index >= channel_count) {
            index = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(CHANNEL_DWELL_MS));
    }
}

esp_err_t wifi_monitor_start(void)
{
    esp_err_t err;

    management_queue = xQueueCreate(
        EVENT_QUEUE_LENGTH,
        sizeof(management_event_t)
    );

    if (management_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    BaseType_t task_result = xTaskCreate(
        monitor_task,
        "wifi_monitor",
        4096,
        NULL,
        5,
        NULL
    );

    if (task_result != pdPASS) {
        vQueueDelete(management_queue);
        management_queue = NULL;
        return ESP_ERR_NO_MEM;
    }

    err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        return err;
    }

    if (err != ESP_OK) {
        return err;
    }

    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();

    ESP_ERROR_CHECK(esp_wifi_init(&config));

    /*
     * STA mode without credentials or connection.
     * This provides a normal Wi-Fi interface while remaining passive.
     */
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    /*
     * Apply Portugal's regulatory domain before starting the radio.
     */
    ESP_ERROR_CHECK(esp_wifi_set_country_code("PT", true));

    /*
     * Register the callback before starting promiscuous reception.
     */
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(promiscuous_rx));


    ESP_ERROR_CHECK(esp_wifi_start());
    /*
     * The C5 supports 2.4 GHz + 5 GHz in AUTO band mode.
     */
    ESP_ERROR_CHECK(esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO));

    /*
     * Set the channel before enabling promiscuous mode.
     */
    ESP_ERROR_CHECK(esp_wifi_set_channel(
        1,
        WIFI_SECOND_CHAN_NONE
    ));

    /*
     * Configure the promiscuous filter BEFORE enabling promiscuous mode.
     * Receive IEEE 802.11 management frames only.
     * The callback classifies frames without transmitting.
     */
    wifi_promiscuous_filter_t filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT
    };

    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));

    /*
     * Now enable promiscuous mode.
     */
    rate_start_us = esp_timer_get_time();
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

    portENTER_CRITICAL(&stats_mux);
    monitor_stats.channel = 1;
    monitor_stats.band_5ghz = false;
    monitor_stats.monitor_ready = true;
    portEXIT_CRITICAL(&stats_mux);

    BaseType_t hopper_result = xTaskCreate(
        channel_hopper_task,
        "wifi_hopper",
        3072,
        NULL,
        4,
        NULL
    );

    if (hopper_result != pdPASS) {
        portENTER_CRITICAL(&stats_mux);
        monitor_stats.monitor_ready = false;
        portEXIT_CRITICAL(&stats_mux);
        ESP_ERROR_CHECK(esp_wifi_set_promiscuous(false));
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}


void wifi_monitor_get_stats(wifi_monitor_stats_t *stats)
{
    if (stats == NULL) {
        return;
    }

    portENTER_CRITICAL(&stats_mux);
    const int64_t now = esp_timer_get_time();
    const int64_t elapsed = now - rate_start_us;
    if (elapsed >= 1000000) {
        const uint32_t delta = monitor_stats.management_frames - rate_start_count;
        monitor_stats.mgmt_per_sec = (uint32_t)((uint64_t)delta * 1000000 / elapsed);
        rate_start_us = now;
        rate_start_count = monitor_stats.management_frames;
    }
    *stats = monitor_stats;
    portEXIT_CRITICAL(&stats_mux);
}

void wifi_monitor_stop(void)
{
    portENTER_CRITICAL(&stats_mux);
    monitor_stats.monitor_ready = false;
    portEXIT_CRITICAL(&stats_mux);
    
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(false));
    ESP_ERROR_CHECK(esp_wifi_stop());
}
