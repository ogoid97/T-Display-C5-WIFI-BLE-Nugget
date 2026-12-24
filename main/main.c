#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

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

static const char *TAG = "LUSI_DISPLAY";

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
static uint32_t uptime_seconds = 0;  /* Continuous uptime counter */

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

static void render_screen(const wifi_monitor_stats_t *stats, const ble_monitor_stats_t *ble_stats)
{
    char line[64];

    /* Clear frame buffer */
    for (int i = 0; i < LCD_WIDTH * LCD_HEIGHT; i++) {
        framebuffer[i] = COLOR_BG;
    }

    /* Update timer - continuous counter regardless of mode */
    uptime_seconds++;

    /* Debug: Log timer every 5 seconds */
    static uint32_t last_log_time = 0;
    if (uptime_seconds % 50 == 0 && uptime_seconds != last_log_time) {
        last_log_time = uptime_seconds;
        uint32_t hours = uptime_seconds / 3600;
        uint32_t minutes = (uptime_seconds % 3600) / 60;
        uint32_t secs = uptime_seconds % 60;
    }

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

    /* === DIVIDER: 2/3 WiFi (213px) | 1/3 BLE (107px) === */
    draw_line(0, 15, 320, 15, COLOR_GRID);  /* Top border */
    draw_line(213, 15, 213, 165, COLOR_GRID); /* Vertical divider at X=213 */

    /* ===== LEFT SIDE: WIFI (2/3) ===== */
    
    /* Row 1: AP, CH, RX, RSSI, Band */
    snprintf(line, sizeof(line), "AP:%lu", (unsigned long)stats->ap_count);
    draw_text(15, 20, line, 1, COLOR_CYAN);
    
    snprintf(line, sizeof(line), "CH:%u", stats->channel);
    draw_text(65, 20, line, 1, COLOR_CYAN);

    snprintf(line, sizeof(line), "TOTAL:%lu", 
             (unsigned long)(stats->beacon_count + stats->probe_requests + 
                           stats->probe_responses + stats->authentication_frames +
                           stats->association_frames + stats->deauthentication_frames +
                           stats->action_frames + stats->disassociation_frames +
                           stats->other_management_frames));
    draw_text(115, 20, line, 1, COLOR_CYAN);
    

    draw_line(0, 29, 213, 29, COLOR_GRID);

    /* Row 2: BEACON, PROBE, AUTH, ASSOC - Labels */
    draw_text(15, 35, "BEACON", 1, COLOR_DARK);
    draw_text(65, 35, "PROBE", 1, COLOR_DARK);
    draw_text(115, 35, "AUTH", 1, COLOR_DARK);
    draw_text(165, 35, "ASSOC", 1, COLOR_DARK);

    /* Row 2: Values */
    snprintf(line, sizeof(line), "%lu", (unsigned long)stats->beacon_count);
    draw_text(15, 44, line, 1, COLOR_CYAN);
    
    snprintf(line, sizeof(line), "%lu", (unsigned long)stats->probe_requests);
    draw_text(65, 44, line, 1, COLOR_CYAN);
    
    snprintf(line, sizeof(line), "%lu", (unsigned long)stats->authentication_frames);
    draw_text(115, 44, line, 1, COLOR_CYAN);
    
    snprintf(line, sizeof(line), "%lu", (unsigned long)stats->association_frames);
    draw_text(165, 44, line, 1, COLOR_CYAN);

    draw_line(0, 53, 213, 53, COLOR_GRID);

    /* Row 3: DEAUTH, PRB-RP, ACTION, DISASSOC - Labels */
    draw_text(15, 59, "DEAUTH", 1, COLOR_DARK);
    draw_text(65, 59, "PRB-RP", 1, COLOR_DARK);
    draw_text(115, 59, "ACTION", 1, COLOR_DARK);
    draw_text(165, 59, "DISASC", 1, COLOR_DARK);

    /* Row 3: Values */
    snprintf(line, sizeof(line), "%lu", (unsigned long)stats->deauthentication_frames);
    draw_text(15, 68, line, 1, COLOR_CYAN);
    
    snprintf(line, sizeof(line), "%lu", (unsigned long)stats->probe_responses);
    draw_text(65, 68, line, 1, COLOR_CYAN);
    
    snprintf(line, sizeof(line), "%lu", (unsigned long)stats->action_frames);
    draw_text(115, 68, line, 1, COLOR_CYAN);
    
    snprintf(line, sizeof(line), "%lu", (unsigned long)stats->disassociation_frames);
    draw_text(165, 68, line, 1, COLOR_CYAN);

    draw_line(0, 77, 213, 77, COLOR_GRID);

    /* Row 4: OTHER MANAGEMENT and STATUS */
    snprintf(line, sizeof(line), "OTHER:%lu", (unsigned long)stats->other_management_frames);
    draw_text(15, 83, line, 1, COLOR_DARK);


    /* Row 5: Total */
    snprintf(line, sizeof(line), "RX:%lu", (unsigned long)stats->rx_count);
    draw_text(15, 98, line, 1, COLOR_DARK);

    draw_line(0, 107, 213, 107, COLOR_GRID);

    /* Row 6: Signal info */
    if (stats->has_signal) {
        snprintf(line, sizeof(line), "RSSI:%d DBM", (int)stats->strongest_rssi);
    } else {
        snprintf(line, sizeof(line), "RSSI:-- DBM");
    }
    draw_text(15, 113, line, 1, COLOR_CYAN);

    draw_line(0, 122, 213, 122, COLOR_GRID);

    draw_line(0, 165, 213, 165, COLOR_GRID);

    /* === BOTTOM: Timer - large display at bottom left === */
    uint32_t hours = uptime_seconds / 3600;
    uint32_t minutes = (uptime_seconds % 3600) / 60;
    uint32_t seconds = uptime_seconds % 60;
    snprintf(line, sizeof(line), "%02lu:%02lu:%02lu", hours, minutes, seconds);
    draw_text(10, 145, line, 2, COLOR_PRIMARY);  /* 2x scale, bottom left */









    /* ===== RIGHT SIDE: BLE (1/3) ===== */
    /* Metrics are sourced from ble_monitor_get_stats(). The scanner remains passive. */

    draw_text(220, 18, "DEVICES", 1, COLOR_DARK);
    if (ble_stats) {
        snprintf(line, sizeof(line), "%lu", (unsigned long)ble_stats->devices_found);
    } else {
        snprintf(line, sizeof(line), "--");
    }
    draw_text(220, 26, line, 1, COLOR_CYAN);
    draw_line(213, 35, 320, 35, COLOR_GRID);

    draw_text(220, 38, "ADV PACKET COUNT", 1, COLOR_DARK);
    if (ble_stats) {
        snprintf(line, sizeof(line), "%lu", (unsigned long)ble_stats->advertisements_rx);
    } else {
        snprintf(line, sizeof(line), "--");
    }
    draw_text(220, 46, line, 1, COLOR_CYAN);
    draw_line(213, 55, 320, 55, COLOR_GRID);

    draw_text(220, 58, "RATE PER SEC", 1, COLOR_DARK);
    if (ble_stats) {
        snprintf(line, sizeof(line), "%lu", (unsigned long)ble_stats->ad_rate_per_sec);
    } else {
        snprintf(line, sizeof(line), "--");
    }
    draw_text(220, 66, line, 1, COLOR_CYAN);
    draw_line(213, 75, 320, 75, COLOR_GRID);

    draw_text(220, 78, "ACTIVITY COUNTER", 1, COLOR_DARK);
    if (ble_stats) {
        snprintf(line, sizeof(line), "%lu", (unsigned long)ble_stats->duckies_detected);
    } else {
        snprintf(line, sizeof(line), "--");
    }
    draw_text(220, 86, line, 1, COLOR_CYAN);
    draw_line(213, 95, 320, 95, COLOR_GRID);

    const bool adv_flood = (ble_stats != NULL) && ble_stats->ad_flood_detected;
    draw_text(220, 98, "ADV FLOOD", 1, adv_flood ? COLOR_MNPINK : COLOR_DARK);
    snprintf(line, sizeof(line), "%s", ble_stats ? (adv_flood ? "YES" : "NO") : "--");
    draw_text(220, 106, line, 1, adv_flood ? COLOR_MNPINK : COLOR_CYAN);
    draw_line(213, 115, 320, 115, COLOR_GRID);

    draw_text(220, 118, "CONN ATTEMPTS", 1, COLOR_DARK);
    if (ble_stats && ble_stats->connection_attempts_available) {
        snprintf(line, sizeof(line), "%lu", (unsigned long)ble_stats->connection_attempts);
    } else {
        /* Not observable by this passive scanner. Kept as a future metric slot. */
        snprintf(line, sizeof(line), "N-A");
    }
    draw_text(220, 126, line, 1, COLOR_YELLOW);
    draw_line(213, 135, 320, 135, COLOR_GRID);

    draw_text(220, 138, "PROXIMITY -30", 1, COLOR_DARK);
    if (ble_stats) {
        snprintf(line, sizeof(line), "%lu", (unsigned long)ble_stats->sus_proximity);
    } else {
        snprintf(line, sizeof(line), "--");
    }
    draw_text(220, 146, line, 1, COLOR_CYAN);
    if (ble_stats && ble_stats->has_signal) {
        snprintf(line, sizeof(line), "RSSI:%d", (int)ble_stats->strongest_rssi);
    } else {
        snprintf(line, sizeof(line), "RSSI:--");
    }
    draw_text(220, 156, line, 1, COLOR_PRIMARY);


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
    wifi_monitor_stats_t last_stats = {0};
    ble_monitor_stats_t ble_stats = {0};

    while (true) {
        wifi_monitor_get_stats(&stats);
        ble_monitor_get_stats(&ble_stats);
        
        /* Always render to keep timer updating */
        render_screen(&stats, &ble_stats);
        last_stats = stats;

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

    wifi_monitor_stats_t initial_stats = {0};
    ble_monitor_stats_t initial_ble_stats = {0};
    render_screen(&initial_stats, &initial_ble_stats);

    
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
