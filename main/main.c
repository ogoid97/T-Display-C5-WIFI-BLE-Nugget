#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <inttypes.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_lcd_io_spi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "wifi_monitor.h"
#include "ble_monitor.h"

#define LCD_WIDTH       320
#define LCD_HEIGHT      170
#define LCD_PIN_RST     23
#define LCD_PIN_SCK     7
#define LCD_PIN_CS      26
#define LCD_PIN_DC      8
#define LCD_PIN_MOSI    9
#define LCD_PIN_BL      25

#define LCD_SPI_CLOCK   (20 * 1000 * 1000)

/* Jumper pin for mode selection at boot */
#define JUMPER_MODE_PIN 0   /* GPIO0: LOW=WiFi, HIGH=BLE */

#define FRAME_BYTES     (LCD_WIDTH * LCD_HEIGHT * sizeof(uint16_t))

/* Operating modes */
typedef enum {
    MODE_WIFI = 0,  /* WiFi AP scanning mode */
    MODE_BLE = 1    /* BLE Duckie detection mode */
} operating_mode_t;

static operating_mode_t current_mode = MODE_WIFI;

static esp_lcd_panel_handle_t panel_handle;
static esp_lcd_panel_io_handle_t io_handle;
static uint16_t *framebuffer;

/* RGB565 colors - Black background with light/dark blue + yellow */
#define COLOR_BG         0x0000     /* Pure black background */
#define COLOR_PRIMARY    0x063F     /* Light blue (primary text/values) */
#define COLOR_DARK       0x043C     /* Dark blue (table structure) */
#define COLOR_LBLUE      0x1EFF     /* LIGHT BLUE */
#define COLOR_GRID       0x0208     /* Dark blue grid lines */
#define COLOR_YELLOW     0xCE40     /* Yellow (app label) */
#define COLOR_DIM        0x0410     /* Dark blue dim text */
#define COLOR_GREEN      0x07F9     /* Green for active mode */
#define COLOR_RED        0xF800     /* Red for flood alert */
#define COLOR_MNPINK     0xF835     /* RMIDNIGHT PINK for flood alert */
#define COLOR_CYAN       0x8EFF     /* RMIDNIGHT PINK for flood alert */

static inline uint16_t lcd_color(uint16_t color)
{
    return __builtin_bswap16(color);
}


/* 5x7 bitmap font: space, A-Z, 0-9, colon, dash */
static const uint8_t font[40][5] = {
    {0,0,0,0,0},                         // SPACE
    {0x7E,0x11,0x11,0x11,0x7E},          // A
    {0x7F,0x49,0x49,0x49,0x36},          // B
    {0x3E,0x41,0x41,0x41,0x22},          // C
    {0x7F,0x41,0x41,0x22,0x1C},          // D
    {0x7F,0x49,0x49,0x49,0x41},          // E
    {0x7F,0x09,0x09,0x09,0x01},          // F
    {0x3E,0x41,0x49,0x49,0x7A},          // G
    {0x7F,0x08,0x08,0x08,0x7F},          // H
    {0x00,0x41,0x7F,0x41,0x00},          // I
    {0x20,0x40,0x41,0x3F,0x01},          // J
    {0x7F,0x08,0x14,0x22,0x41},          // K
    {0x7F,0x40,0x40,0x40,0x40},          // L
    {0x7F,0x02,0x0C,0x02,0x7F},          // M
    {0x7F,0x04,0x08,0x10,0x7F},          // N
    {0x3E,0x41,0x41,0x41,0x3E},          // O
    {0x7F,0x09,0x09,0x09,0x06},          // P
    {0x3E,0x41,0x51,0x21,0x5E},          // Q
    {0x7F,0x09,0x19,0x29,0x46},          // R
    {0x46,0x49,0x49,0x49,0x31},          // S
    {0x01,0x01,0x7F,0x01,0x01},          // T
    {0x3F,0x40,0x40,0x40,0x3F},          // U
    {0x1F,0x20,0x40,0x20,0x1F},          // V
    {0x3F,0x40,0x38,0x40,0x3F},          // W
    {0x63,0x14,0x08,0x14,0x63},          // X
    {0x07,0x08,0x70,0x08,0x07},          // Y
    {0x61,0x51,0x49,0x45,0x43},          // Z
    {0x3E,0x51,0x49,0x45,0x3E},          // 0
    {0x00,0x42,0x7F,0x40,0x00},          // 1
    {0x42,0x61,0x51,0x49,0x46},          // 2
    {0x21,0x41,0x45,0x4B,0x31},          // 3
    {0x18,0x14,0x12,0x7F,0x10},          // 4
    {0x27,0x45,0x45,0x45,0x39},          // 5
    {0x3C,0x4A,0x49,0x49,0x30},          // 6
    {0x01,0x71,0x09,0x05,0x03},          // 7
    {0x36,0x49,0x49,0x49,0x36},          // 8
    {0x06,0x49,0x49,0x29,0x1E},          // 9
    {0x00,0x36,0x36,0x00,0x00},          // :
    {0x08,0x08,0x08,0x08,0x08},          // -
    {0x00,0x60,0x60,0x00,0x00},          // .
}; 

static void draw_rect(int x, int y, int w, int h, uint16_t color)
{
    if (x < 0 || y < 0 || w <= 0 || h <= 0) {
        return;
    }

    if (x + w > LCD_WIDTH) w = LCD_WIDTH - x;
    if (y + h > LCD_HEIGHT) h = LCD_HEIGHT - y;

    for (int row = y; row < y + h; row++) {
        for (int col = x; col < x + w; col++) {
            framebuffer[row * LCD_WIDTH + col] = lcd_color(color);
        }
    }
}

static int glyph_index(char c)
{
    if (c == ' ') return 0;
    if (c >= 'A' && c <= 'Z') return 1 + c - 'A';
    if (c >= '0' && c <= '9') return 27 + c - '0';
    if (c == ':') return 37;
    if (c == '-') return 38;
    if (c == '.') return 39;
    return 0;
}

static void draw_char(int x, int y, char c, int scale, uint16_t color)
{
    const uint8_t *glyph = font[glyph_index(c)];

    for (int col = 0; col < 5; col++) {
        for (int row = 0; row < 7; row++) {
            if (glyph[col] & (1U << row)) {
                draw_rect(
                    x + col * scale,
                    y + row * scale,
                    scale,
                    scale,
                    color
                );
            }
        }
    }
}

static void draw_text(int x, int y, const char *text, int scale,
                      uint16_t color)
{
    while (*text) {
        draw_char(x, y, *text, scale, color);
        x += 6 * scale;
        text++;
    }
}

static uint32_t frame_counter = 0;
static int64_t uptime_start_time_us = 0;  /* Continuous uptime counter */

static void draw_line(int x1, int y1, int x2, int y2, uint16_t color)
{
    int dx = abs(x2 - x1);
    int dy = abs(y2 - y1);
    int sx = (x1 < x2) ? 1 : -1;
    int sy = (y1 < y2) ? 1 : -1;
    int err = dx - dy;

    while (true) {
        if (x1 >= 0 && x1 < LCD_WIDTH && y1 >= 0 && y1 < LCD_HEIGHT) {
            framebuffer[y1 * LCD_WIDTH + x1] = lcd_color(color);
        }
        if (x1 == x2 && y1 == y2) break;
        int e2 = 2 * err;
        if (e2 > -dy) err -= dy, x1 += sx;
        if (e2 < dx) err += dx, y1 += sy;
    }
}

/* Each cell has a fixed label and value area. A uint32_t needs at most
 * 59 pixels at scale 1 or 118 at scale 2, including internal spacing. */
static void draw_grid(int columns, int rows)
{
    for (int i = 0; i <= rows; ++i) {
        int y = 15 + i * 120 / rows;
        draw_line(0, y, LCD_WIDTH - 1, y, COLOR_GRID);
    }
    for (int i = 1; i < columns; ++i) {
        int x = i * LCD_WIDTH / columns;
        draw_line(x, 15, x, 135, COLOR_GRID);
    }
}

static void metric(int index, const char *label, uint32_t count,
                   const char *override_text, uint16_t color)
{
    const bool wifi = current_mode == MODE_WIFI;
    const int columns = wifi ? 4 : 2;
    const int width = LCD_WIDTH / columns;
    const int scale = wifi ? 1 : 2;
    const int center = (index % columns) * width + width / 2;
    const int top = 15 + (index / columns) * (wifi ? 24 : 30);
    char digits[11];
    if (!override_text) {
        snprintf(digits, sizeof(digits), "%" PRIu32, count);
        override_text = digits;
    }
    draw_text(center - 3 * (int)strlen(label), top + 4, label, 1, COLOR_DARK);
    draw_text(center - 3 * scale * (int)strlen(override_text), top + 13,
              override_text, scale, color);
}

static void counter(int index, const char *label, uint32_t count)
{
    metric(index, label, count, NULL, COLOR_CYAN);
}

static void signal_cell(int index, const char *label, bool valid, int8_t rssi)
{
    char value[8] = "--";
    if (valid) snprintf(value, sizeof(value), "%d", (int)rssi);
    metric(index, label, 0, value, COLOR_CYAN);
}

static void draw_wifi(const wifi_monitor_stats_t *s)
{
    draw_grid(4, 5);
    counter(0, "APS", s->ap_count);
    counter(1, "CHANNEL", s->channel);
    signal_cell(2, "PEAK DBM", s->has_signal, s->strongest_rssi);
    counter(3, "MGMT PER SEC", s->mgmt_per_sec);

    counter(4, "BEACONS", s->beacon_count);
    counter(5, "PROBE REQ", s->probe_requests);
    counter(6, "PROBE RESP", s->probe_responses);
    counter(7, "MGMT TOTAL", s->management_frames);

    counter(8, "AUTH", s->authentication_frames);
    counter(9, "ASSOC", s->association_frames);
    counter(10, "DEAUTH", s->deauthentication_frames);
    counter(11, "DISASSOC", s->disassociation_frames);

    counter(12, "ACTION", s->action_frames);
    counter(13, "OTHER", s->other_management_frames);
    counter(14, "RETRIES", s->retry_frames);
    counter(15, "RX", s->rx_count);

    counter(16, "2.4G MGMT", s->frames_24ghz);
    counter(17, "5G MGMT", s->frames_5ghz);
    counter(18, "REJECTED", s->rejected_frames);
    counter(19, "AP Q DROPS", s->ap_queue_drops);
}

static void draw_ble(const ble_monitor_stats_t *s)
{
    draw_grid(2, 4);
    counter(0, "DEVICES", s->devices_found);
    counter(1, "ADV PACKETS", s->advertisements_rx);
    counter(2, "ADV PER SEC", s->ad_rate_per_sec);
    signal_cell(3, "STRONGEST DBM", s->has_signal, s->strongest_rssi);
    counter(4, "ACTIVITY COUNTER", s->duckies_detected);
    counter(5, "PROXIMITY -30 DBM", s->sus_proximity);
    metric(6, "ADV FLOOD", 0, s->ad_flood_detected ? "YES" : "NO",
           s->ad_flood_detected ? COLOR_MNPINK : COLOR_CYAN);
    metric(7, "CONN ATTEMPTS", s->connection_attempts,
           s->connection_attempts_available ? NULL : "N-A", COLOR_YELLOW);
}

static void render_screen(const wifi_monitor_stats_t *stats, const ble_monitor_stats_t *ble_stats)
{
    char line[64];

    /* Clear frame buffer */
    for (int i = 0; i < LCD_WIDTH * LCD_HEIGHT; i++) {
        framebuffer[i] = COLOR_BG;
    }

    /* Calculate actual elapsed uptime */
    uint64_t elapsed_ms =
        (uint64_t)((esp_timer_get_time() - uptime_start_time_us) / 1000ULL);

    uint64_t hours = elapsed_ms / 3600000ULL;
    uint32_t minutes = (elapsed_ms / 60000ULL) % 60;
    uint32_t seconds = (elapsed_ms / 1000ULL) % 60;
    uint32_t milliseconds = elapsed_ms % 1000;

    /* === TOP HEADER: APPLICATION LABEL === */
    draw_text(50, 5, "LUSI SCANNER", 1, COLOR_MNPINK);

    if (current_mode == MODE_WIFI) {
        snprintf(line, sizeof(line), "%s", stats->band_5ghz ? "5G" : "2.4G");
        draw_text(190, 5, line, 1, COLOR_PRIMARY);
    }
    
    /* Mode indicator - GREEN for active mode */
    if (current_mode == MODE_WIFI) {
        draw_text(230, 5, "[WIFI]", 1, COLOR_GREEN);
    } else {
        draw_text(240, 5, "[BLE]", 1, (ble_stats && ble_stats->monitor_ready) ? COLOR_GREEN : COLOR_LBLUE);
    }

    if (current_mode == MODE_WIFI) {
        draw_wifi(stats);
    } else {
        draw_ble(ble_stats);
    }

    /* === BOTTOM: REAL-TIME UPTIME === */
    snprintf(
        line,
        sizeof(line),
        "%02" PRIu64 ":%02" PRIu32 ":%02" PRIu32 ".%03" PRIu32,
        hours,
        minutes,
        seconds,
        milliseconds
    );

    draw_text(10, 145, line, 2, COLOR_PRIMARY);
    draw_line(0, 165, 320, 165, COLOR_GRID);  /* Bottom border */

    ESP_ERROR_CHECK(
        esp_lcd_panel_draw_bitmap(
            panel_handle,
            0, 0,
            LCD_WIDTH, LCD_HEIGHT,
            framebuffer
        )
    );

    frame_counter++;
}

static void display_task(void *argument)
{
    (void)argument;

    wifi_monitor_stats_t stats = {0};
    ble_monitor_stats_t ble_stats = {0};

    while (true) {
        if (current_mode == MODE_WIFI) {
            wifi_monitor_get_stats(&stats);
            render_screen(&stats, NULL);
        } else {
            ble_monitor_get_stats(&ble_stats);
            render_screen(NULL, &ble_stats);
        }

        vTaskDelay(pdMS_TO_TICKS(100));  /* Reduced: check every 100ms */
    }
}


static void lcd_init(void)
{
    ESP_ERROR_CHECK(gpio_reset_pin(LCD_PIN_BL));
    ESP_ERROR_CHECK(gpio_set_direction(LCD_PIN_BL, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(LCD_PIN_BL, 1));
    ESP_ERROR_CHECK(gpio_reset_pin(LCD_PIN_RST));
    ESP_ERROR_CHECK(gpio_set_direction(LCD_PIN_RST, GPIO_MODE_OUTPUT));

    spi_bus_config_t bus_config = {
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = LCD_PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = FRAME_BYTES + 8,
    };

    ESP_ERROR_CHECK(
        spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_CH_AUTO)
    );

    esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = LCD_PIN_CS,
        .dc_gpio_num = LCD_PIN_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_SPI_CLOCK,
        .trans_queue_depth = 10,
        .on_color_trans_done = NULL,
        .user_ctx = NULL,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_io_spi(
            (esp_lcd_spi_bus_handle_t)SPI2_HOST,
            &io_config,
            &io_handle
        )
    );

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = -1,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_st7789(
            io_handle,
            &panel_config,
            &panel_handle
        )
    );

    ESP_ERROR_CHECK(gpio_set_level(LCD_PIN_RST, 1));
    esp_rom_delay_us(25000);

    ESP_ERROR_CHECK(gpio_set_level(LCD_PIN_RST, 0));
    esp_rom_delay_us(25000);

    ESP_ERROR_CHECK(gpio_set_level(LCD_PIN_RST, 1));
    esp_rom_delay_us(125000);


    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));

    ESP_ERROR_CHECK(
        esp_lcd_panel_mirror(panel_handle, true, false)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_swap_xy(panel_handle, true)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_invert_color(panel_handle, true)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_set_gap(panel_handle, 0, 35)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_disp_on_off(panel_handle, true)
    );

}


static operating_mode_t detect_mode_from_jumper(void)
{
    gpio_config_t jumper_config = {
        .pin_bit_mask = (1ULL << JUMPER_MODE_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&jumper_config));
    vTaskDelay(pdMS_TO_TICKS(100));
    
    uint32_t jumper_state = gpio_get_level(JUMPER_MODE_PIN);
    /* With pullup: 
       - Jumper connected to GND = LOW = WiFi Mode
       - Jumper not connected = HIGH = BLE Mode */
    operating_mode_t selected_mode = (jumper_state == 0) ? MODE_WIFI : MODE_BLE;
    
    
    return selected_mode;
}

void app_main(void)
{
    uptime_start_time_us = esp_timer_get_time();
    /* Initialize NVS - required for Bluetooth and WiFi */
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES || nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    if (nvs_ret != ESP_OK) {
        return;
    }

    framebuffer = heap_caps_malloc(
        FRAME_BYTES,
        MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL
    );

    if (framebuffer == NULL) {
        return;
    }

    lcd_init();

    /* Detect mode from jumper pin at boot */
    current_mode = detect_mode_from_jumper();
    
    if (current_mode == MODE_WIFI) {
        ESP_ERROR_CHECK(wifi_monitor_start());
    } else {
        ESP_ERROR_CHECK(ble_monitor_start());
    }

    BaseType_t display_result = xTaskCreate(
        display_task,
        "display_task",
        4096,
        NULL,
        4,
        NULL
    );

    if (display_result != pdPASS) {
        return;
    }

}
