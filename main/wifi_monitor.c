#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "wifi_monitor.h"

#define EVENT_QUEUE_LENGTH    16
#define MAX_TRACKED_APS       100
#define SSID_LENGTH           100
#define CHANNEL_DWELL_MS 300
static const char *TAG = "LUSI_WIFI";

typedef enum {
    MGMT_EVENT_AP_ADVERTISEMENT = 0,
    MGMT_EVENT_PROBE_REQUEST,
    MGMT_EVENT_OTHER
} management_event_kind_t;

typedef struct {
    management_event_kind_t kind;
    uint8_t subtype;
    uint8_t source[6];
    uint8_t bssid[6];
    char ssid[SSID_LENGTH + 1];
    int8_t rssi;
    uint8_t channel;
    uint8_t security;
} management_event_t;

typedef struct {
    bool used;
    uint8_t bssid[6];
    char ssid[SSID_LENGTH + 1];
    int8_t rssi;
    uint8_t channel;
    uint8_t security;
    uint32_t seen;
} ap_record_t;

enum {
    SECURITY_OPEN = 0,
    SECURITY_WEP,
    SECURITY_WPA,
    SECURITY_RSN
};

static QueueHandle_t management_queue;
static ap_record_t ap_table[MAX_TRACKED_APS];
static uint32_t total_beacons;
static uint32_t dropped_events;

static wifi_monitor_stats_t monitor_stats;
static portMUX_TYPE stats_mux = portMUX_INITIALIZER_UNLOCKED;


/* Temporary receive diagnostics. */
static volatile uint32_t rx_callback_total;
static volatile uint32_t rx_mgmt_total;
static volatile uint32_t rx_other_total;
static volatile uint32_t rx_short_frames;
static volatile uint32_t rx_non_beacon_mgmt;
static volatile uint32_t rx_beacon_candidates;
static volatile uint32_t rx_parse_rejects;
static volatile uint32_t rx_queue_drops;
static volatile bool rx_sample_valid;
static volatile uint16_t rx_sample_dump_len;
static volatile uint16_t rx_sample_sig_len;
static volatile uint8_t rx_sample_fc;
static volatile uint8_t rx_sample_channel;
static volatile int8_t rx_sample_rssi;

static const char *security_name(uint8_t security)
{
    switch (security) {
    case SECURITY_OPEN: return "OPEN";
    case SECURITY_WEP:  return "WEP";
    case SECURITY_WPA:  return "WPA";
    case SECURITY_RSN:  return "RSN";
    default:            return "UNKNOWN";
    }
}

static void parse_ssid_information_elements(
    const uint8_t *frame,
    uint16_t length,
    size_t offset,
    char *ssid
)
{
    ssid[0] = '\0';

    while (offset + 2 <= length) {
        const uint8_t id = frame[offset];
        const uint8_t size = frame[offset + 1];
        offset += 2;

        if (offset + size > length) {
            break;
        }

        if (id == 0) {
            size_t copy_length = size;

            if (copy_length > SSID_LENGTH) {
                copy_length = SSID_LENGTH;
            }

            for (size_t i = 0; i < copy_length; i++) {
                const uint8_t c = frame[offset + i];
                ssid[i] = (c >= 32 && c <= 126) ? (char)c : '.';
            }

            ssid[copy_length] = '\0';
            return;
        }

        offset += size;
    }
}

static bool parse_ap_advertisement(
    const wifi_promiscuous_pkt_t *packet,
    management_event_t *event
)
{
    const uint8_t *frame = packet->payload;
    uint16_t length = packet->rx_ctrl.sig_len;

    /* ESP32 includes FCS (4 bytes) in sig_len, but we don't process it. */
    if (length >= 4) {
        length -= 4;
    } else {
        return false;
    }

    /* Beacon and Probe Response: 24-byte header + 12 fixed bytes minimum. */
    if (length < 36 || length > 2500) {
        return false;
    }

    if ((frame[0] & 0xFC) != 0x80 &&
        (frame[0] & 0xFC) != 0x50) {
        return false;
    }

    event->kind = MGMT_EVENT_AP_ADVERTISEMENT;
    event->subtype = frame[0] & 0xFC;

    memcpy(event->bssid, frame + 16, 6);
    memcpy(event->source, frame + 10, 6);

    event->rssi = packet->rx_ctrl.rssi;
    event->channel = packet->rx_ctrl.channel;
    event->ssid[0] = '\0';

    const uint16_t capability =
        (uint16_t)frame[34] | ((uint16_t)frame[35] << 8);

    bool has_rsn = false;
    bool has_wpa = false;

    event->security =
        (capability & 0x0010) ? SECURITY_WEP : SECURITY_OPEN;

    size_t offset = 36;

    while (offset + 2 <= length) {
        const uint8_t id = frame[offset];
        const uint8_t size = frame[offset + 1];
        offset += 2;

        if (offset + size > length) {
            break;
        }

        const uint8_t *data = frame + offset;

        if (id == 0) {
            size_t copy_length = size;

            if (copy_length > SSID_LENGTH) {
                copy_length = SSID_LENGTH;
            }

            for (size_t i = 0; i < copy_length; i++) {
                const uint8_t c = data[i];
                event->ssid[i] =
                    (c >= 32 && c <= 126) ? (char)c : '.';
            }

            event->ssid[copy_length] = '\0';
        } else if (id == 48) {
            has_rsn = true;
        } else if (
            id == 221 &&
            size >= 4 &&
            data[0] == 0x00 &&
            data[1] == 0x50 &&
            data[2] == 0xF2 &&
            data[3] == 0x01
        ) {
            has_wpa = true;
        }

        offset += size;
    }

    if (has_rsn) {
        event->security = SECURITY_RSN;
    } else if (has_wpa) {
        event->security = SECURITY_WPA;
    }

    return true;
}

static bool parse_probe_request(
    const wifi_promiscuous_pkt_t *packet,
    management_event_t *event
)
{
    const uint8_t *frame = packet->payload;
    uint16_t length = packet->rx_ctrl.sig_len;

    /* ESP32 includes FCS (4 bytes) in sig_len. */
    if (length >= 4) {
        length -= 4;
    } else {
        return false;
    }

    /* Probe Request: 24-byte management header, followed by IEs. */
    if (length < 24 || length > 2500) {
        return false;
    }

    if ((frame[0] & 0xFC) != 0x40) {
        return false;
    }

    event->kind = MGMT_EVENT_PROBE_REQUEST;
    event->subtype = 0x40;

    /* Address 2 is the transmitting client address. */
    memcpy(event->source, frame + 10, 6);

    event->rssi = packet->rx_ctrl.rssi;
    event->channel = packet->rx_ctrl.channel;
    event->ssid[0] = '\0';

    parse_ssid_information_elements(
        frame,
        length,
        24,
        event->ssid
    );

    return true;
}

static void promiscuous_rx(
    void *buffer,
    wifi_promiscuous_pkt_type_t type
)
{
    rx_callback_total++;
    
    /* Log EVERY callback */
    static uint32_t callback_count = 0;
    callback_count++;

    
    /* Log first callback ever received */
    static bool first_callback = true;
    if (first_callback) {
        first_callback = false;
    }

    portENTER_CRITICAL(&stats_mux);
    monitor_stats.rx_count++;
    portEXIT_CRITICAL(&stats_mux);

    if (buffer == NULL) {
        return;
    }

    /*
     * Log the first occurrence of each promiscuous packet type.
     * ESP-IDF documents wifi_promiscuous_pkt_t for all four types.
     * MISC has zero payload, so never dereference its payload.
     */
    static uint32_t rx_type_log_mask = 0;
    const uint32_t type_value = (uint32_t)type;

    if (type_value <= (uint32_t)WIFI_PKT_MISC) {
        const uint32_t type_bit = 1U << type_value;

        if ((rx_type_log_mask & type_bit) == 0) {
            rx_type_log_mask |= type_bit;

            const wifi_promiscuous_pkt_t *sample = buffer;
            const uint16_t sample_len = sample->rx_ctrl.sig_len;
            const unsigned first_byte_valid =
                (type != WIFI_PKT_MISC && sample_len > 0);

        }
    } 

    if (type != WIFI_PKT_MGMT) {
        rx_other_total++;
        return;
    }

    rx_mgmt_total++;

    const wifi_promiscuous_pkt_t *packet = buffer;
    const uint8_t *frame = packet->payload;
    uint16_t payload_len = packet->rx_ctrl.sig_len;

    /* ESP32 includes FCS (4 bytes) in sig_len. */
    if (payload_len >= 4) {
        payload_len -= 4;
    }

    if (!rx_sample_valid) {
        rx_sample_dump_len = packet->rx_ctrl.dump_len;
        rx_sample_sig_len = packet->rx_ctrl.sig_len;
        rx_sample_fc = payload_len > 0 ? frame[0] : 0;
        rx_sample_channel = packet->rx_ctrl.channel;
        rx_sample_rssi = packet->rx_ctrl.rssi;
        rx_sample_valid = true;
        
    }

    /* Every management frame has a 24-byte MAC header. */
    if (payload_len < 24 || payload_len > 2500) {
        rx_short_frames++;
        return;
    }

    /* Accept only protocol version 0, management frame type. */
    if ((frame[0] & 0x03) != 0 || (frame[0] & 0x0C) != 0) {
        rx_non_beacon_mgmt++;
        return;
    }

    const uint8_t subtype = frame[0] & 0xFC;
    management_event_t event = {0};

    event.subtype = subtype;
    event.rssi = packet->rx_ctrl.rssi;
    event.channel = packet->rx_ctrl.channel;

    if (subtype == 0x80 || subtype == 0x50) {
        if (subtype == 0x80) {
            rx_beacon_candidates++;
        } else {
            rx_non_beacon_mgmt++;
        }

        if (!parse_ap_advertisement(packet, &event)) {
            rx_parse_rejects++;
            return;
        }
        
    } else if (subtype == 0x40) {
        rx_non_beacon_mgmt++;

        if (!parse_probe_request(packet, &event)) {
            rx_parse_rejects++;
            return;
        }
    } else {
        rx_non_beacon_mgmt++;

        event.kind = MGMT_EVENT_OTHER;
        memcpy(event.source, frame + 10, 6);
        memcpy(event.bssid, frame + 16, 6);
    }

    if (xQueueSend(management_queue, &event, 0) != pdTRUE) {
        rx_queue_drops++;
        dropped_events++;
    } 
}

static void update_ap_table(const management_event_t *event)
{
    ap_record_t *record = NULL;
    ap_record_t *free_record = NULL;

    for (size_t i = 0; i < MAX_TRACKED_APS; i++) {
        if (!ap_table[i].used) {
            if (free_record == NULL) {
                free_record = &ap_table[i];
            }
            continue;
        }

        if (memcmp(ap_table[i].bssid, event->bssid, 6) == 0) {
            record = &ap_table[i];
            break;
        }
    }

    if (record == NULL) {
        record = free_record;
    }

    if (record == NULL) {
        return;
    }

    const bool is_new_record = !record->used;

    if (!record->used) {
        memset(record, 0, sizeof(*record));
        record->used = true;
        memcpy(record->bssid, event->bssid, 6);
    }

    memcpy(record->ssid, event->ssid, sizeof(record->ssid));
    record->rssi = event->rssi;
    record->channel = event->channel;
    record->security = event->security;
    record->seen++;

    portENTER_CRITICAL(&stats_mux);

    if (is_new_record) {
        monitor_stats.ap_count++;
    }

    if (event->subtype == 0x80) {
        total_beacons++;
        monitor_stats.beacon_count++;
    } else if (event->subtype == 0x50) {
        monitor_stats.probe_responses++;
    }

    monitor_stats.channel = event->channel;

    if (!monitor_stats.has_signal ||
        event->rssi > monitor_stats.strongest_rssi) {
        monitor_stats.strongest_rssi = event->rssi;
        monitor_stats.has_signal = true;
    }

    portEXIT_CRITICAL(&stats_mux);

}

static void process_management_event(const management_event_t *event)
{
    if (event->kind == MGMT_EVENT_AP_ADVERTISEMENT) {
        update_ap_table(event);
        return;
    }

    if (event->kind == MGMT_EVENT_PROBE_REQUEST) {
        portENTER_CRITICAL(&stats_mux);
        monitor_stats.probe_requests++;
        portEXIT_CRITICAL(&stats_mux);

        return;
    }

    portENTER_CRITICAL(&stats_mux);

    switch (event->subtype) {
    case 0x00: /* Association Request */
    case 0x10: /* Association Response */
    case 0x20: /* Reassociation Request */
    case 0x30: /* Reassociation Response */
        monitor_stats.association_frames++;
        break;

    case 0xB0: /* Authentication */
        monitor_stats.authentication_frames++;
        break;

    case 0xC0: /* Deauthentication */
        monitor_stats.deauthentication_frames++;
        break;

    case 0xA0: /* Disassociation */
        monitor_stats.disassociation_frames++;
        break;

    case 0xD0: /* Action */
        monitor_stats.action_frames++;
        break;

    default:
        monitor_stats.other_management_frames++;
        break;
    }

    portEXIT_CRITICAL(&stats_mux);

}

static void monitor_task(void *argument)
{
    management_event_t event;
    (void)argument;

    while (true) {
        if (xQueueReceive(
                management_queue,
                &event,
                pdMS_TO_TICKS(5000)
            ) == pdTRUE) {
            process_management_event(&event);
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
    //1,

    /* 5 GHz: lower and DFS channel blocks */
    //36, 40, 44, 48,
    //52, 56, 60, 64,
    //100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140

    //56, 132, 
    108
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
