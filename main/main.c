/*
 * GC9A01 1.28" 240x240 round TFT Christmas Eve snow-globe scene for Hezhou CORE-ESP32S3
 * ESP-IDF, esp_lcd panel IO (SPI) + manual GC9A01 init sequence.
 * No third-party component dependency.
 *
 * Wiring (same as the user's LuatOS wiring, do not change):
 *   LCD VCC -> 3V3
 *   LCD GND -> GND
 *   LCD SCL -> GPIO18  (SPI SCLK)
 *   LCD SDA -> GPIO17  (SPI MOSI)
 *   LCD DC  -> GPIO15
 *   LCD CS  -> GPIO14
 *   LCD RST -> GPIO13
 *
 * Init sequence: TFT_eSPI GC9A01_Init.h sequence, plus
 * MADCTL (0x36) = 0x08 (BGR colour order, rotation 0) and
 * COLMOD (0x3A) = 0x05 (RGB565, already in the sequence).
 * Pixel data is sent high byte first (RGB565 big-endian on the wire).
 */
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_timer.h"
#include <time.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_check.h"

static const char *TAG = "gc9a01";

#define LCD_HOST        SPI2_HOST
#define PIN_SCLK        18
#define PIN_MOSI        17
#define PIN_DC          15
#define PIN_CS          14
#define PIN_RST         13

#define LCD_W           240
#define LCD_H           240
#define LCD_PCLK_HZ     (10 * 1000 * 1000)
#define CHUNK_ROWS      20

static esp_lcd_panel_io_handle_t s_io = NULL;
static SemaphoreHandle_t s_color_done = NULL;

typedef struct {
    uint8_t cmd;
    uint8_t data[16];
    uint8_t len;
    uint16_t delay_ms;
} gc9a01_init_cmd_t;

/* TFT_eSPI GC9A01 init sequence (verified against GC9A01_Init.h),
 * with MADCTL inserted after display-function control. */
static const gc9a01_init_cmd_t s_init_cmds[] = {
    {0xEF, {0}, 0, 0},
    {0xEB, {0x14}, 1, 0},
    {0xFE, {0}, 0, 0},
    {0xEF, {0}, 0, 0},
    {0xEB, {0x14}, 1, 0},
    {0x84, {0x40}, 1, 0},
    {0x85, {0xFF}, 1, 0},
    {0x86, {0xFF}, 1, 0},
    {0x87, {0xFF}, 1, 0},
    {0x88, {0x0A}, 1, 0},
    {0x89, {0x21}, 1, 0},
    {0x8A, {0x00}, 1, 0},
    {0x8B, {0x80}, 1, 0},
    {0x8C, {0x01}, 1, 0},
    {0x8D, {0x01}, 1, 0},
    {0x8E, {0xFF}, 1, 0},
    {0x8F, {0xFF}, 1, 0},
    {0xB6, {0x00, 0x20}, 2, 0},          /* display function control */
    {0x36, {0x08}, 1, 0},                /* MADCTL: BGR, rotation 0 */
    {0x3A, {0x05}, 1, 0},                /* COLMOD: RGB565 */
    {0x90, {0x08, 0x08, 0x08, 0x08}, 4, 0},
    {0xBD, {0x06}, 1, 0},
    {0xBC, {0x00}, 1, 0},
    {0xFF, {0x60, 0x01, 0x04}, 3, 0},
    {0xC3, {0x13}, 1, 0},
    {0xC4, {0x13}, 1, 0},
    {0xC9, {0x22}, 1, 0},
    {0xBE, {0x11}, 1, 0},
    {0xE1, {0x10, 0x0E}, 2, 0},
    {0xDF, {0x21, 0x0C, 0x02}, 3, 0},
    {0xF0, {0x45, 0x09, 0x08, 0x08, 0x26, 0x2A}, 6, 0},
    {0xF1, {0x43, 0x70, 0x72, 0x36, 0x37, 0x6F}, 6, 0},
    {0xF2, {0x45, 0x09, 0x08, 0x08, 0x26, 0x2A}, 6, 0},
    {0xF3, {0x43, 0x70, 0x72, 0x36, 0x37, 0x6F}, 6, 0},
    {0xED, {0x1B, 0x0B}, 2, 0},
    {0xAE, {0x77}, 1, 0},
    {0xCD, {0x63}, 1, 0},
    {0x70, {0x07, 0x07, 0x04, 0x0E, 0x0F, 0x09, 0x07, 0x08, 0x03}, 9, 0},
    {0xE8, {0x34}, 1, 0},
    {0x62, {0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70}, 12, 0},
    {0x63, {0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13, 0x71, 0xF3, 0x70, 0x70}, 12, 0},
    {0x64, {0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07}, 7, 0},
    {0x66, {0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00, 0x00, 0x00}, 10, 0},
    {0x67, {0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98}, 10, 0},
    {0x74, {0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00}, 7, 0},
    {0x98, {0x3E, 0x07}, 2, 0},
    {0x35, {0}, 0, 0},                   /* tearing effect line on */
    {0x21, {0}, 0, 0},                   /* display inversion on */
    {0x11, {0}, 0, 120},                 /* sleep out */
    {0x29, {0}, 0, 20},                  /* display on */
};

static bool on_color_trans_done(esp_lcd_panel_io_handle_t panel_io,
                                esp_lcd_panel_io_event_data_t *edata,
                                void *user_ctx)
{
    BaseType_t high_task_woken = pdFALSE;
    xSemaphoreGiveFromISR((SemaphoreHandle_t)user_ctx, &high_task_woken);
    return high_task_woken == pdTRUE;
}

static void lcd_reset(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PIN_RST,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    gpio_set_level(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
}

static esp_err_t lcd_init_panel(void)
{
    s_color_done = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_color_done, ESP_ERR_NO_MEM, TAG, "semaphore");

    spi_bus_config_t buscfg = {
        .sclk_io_num = PIN_SCLK,
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_W * CHUNK_ROWS * sizeof(uint16_t),
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO),
                        TAG, "spi_bus_initialize");

    esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = PIN_CS,
        .dc_gpio_num = PIN_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_PCLK_HZ,
        .trans_queue_depth = 10,
        .on_color_trans_done = on_color_trans_done,
        .user_ctx = s_color_done,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_RETURN_ON_ERROR(
        esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config, &s_io),
        TAG, "esp_lcd_new_panel_io_spi");

    lcd_reset();

    for (size_t i = 0; i < sizeof(s_init_cmds) / sizeof(s_init_cmds[0]); i++) {
        const gc9a01_init_cmd_t *c = &s_init_cmds[i];
        ESP_RETURN_ON_ERROR(
            esp_lcd_panel_io_tx_param(s_io, c->cmd, c->len ? c->data : NULL, c->len),
            TAG, "init cmd 0x%02X", c->cmd);
        if (c->delay_ms) {
            vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
        }
    }
    ESP_LOGI(TAG, "GC9A01 init done (SPI mode 0, %d Hz)", LCD_PCLK_HZ);
    return ESP_OK;
}

/* ---- Christmas Eve snow-globe scene, 240x240 RGB565 framebuffer ---- */
#define RGB565(r, g, b) ((uint16_t)(((r) & 0xF8) << 8 | ((g) & 0xFC) << 3 | ((b) >> 3)))
#define COL_NAVY_TOP   RGB565(6, 14, 42)
#define COL_NAVY_BOT   RGB565(18, 42, 86)
#define COL_SNOW       RGB565(238, 246, 255)
#define COL_SNOW_SHADE RGB565(196, 216, 240)
#define COL_TREE_DARK  RGB565(10, 92, 52)
#define COL_TREE       RGB565(16, 128, 70)
#define COL_TREE_LITE  RGB565(34, 168, 92)
#define COL_TRUNK      RGB565(110, 72, 40)
#define COL_GOLD       RGB565(255, 196, 48)
#define COL_RED        RGB565(232, 48, 56)
#define COL_CYAN       RGB565(72, 216, 232)
#define COL_WHITE      RGB565(255, 255, 255)
#define COL_MOON       RGB565(255, 240, 196)

#include "bg_day.h"
#include "bg_night.h"
#include "sprites_day.h"
#include "sprites_night.h"

static uint16_t *s_fb = NULL;

static void px(int x, int y, uint16_t c)
{
    if (x >= 0 && x < LCD_W && y >= 0 && y < LCD_H) s_fb[y * LCD_W + x] = c;
}

static void fill_circle(int cx, int cy, int r, uint16_t c)
{
    for (int y = cy - r; y <= cy + r; y++)
        for (int x = cx - r; x <= cx + r; x++) {
            int dx = x - cx, dy = y - cy;
            if (dx * dx + dy * dy <= r * r) px(x, y, c);
        }
}

static void fill_triangle(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c)
{
    int minx = x0 < x1 ? (x0 < x2 ? x0 : x2) : (x1 < x2 ? x1 : x2);
    int maxx = x0 > x1 ? (x0 > x2 ? x0 : x2) : (x1 > x2 ? x1 : x2);
    int miny = y0 < y1 ? (y0 < y2 ? y0 : y2) : (y1 < y2 ? y1 : y2);
    int maxy = y0 > y1 ? (y0 > y2 ? y0 : y2) : (y1 > y2 ? y1 : y2);
    int d = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
    if (d == 0) return;
    for (int y = miny; y <= maxy; y++)
        for (int x = minx; x <= maxx; x++) {
            int a = (y1 - y2) * (x - x2) + (x2 - x1) * (y - y2);
            int b = (y2 - y0) * (x - x2) + (x0 - x2) * (y - y2);
            int cc = d - a - b;
            if ((d > 0 && a >= 0 && b >= 0 && cc >= 0) ||
                (d < 0 && a <= 0 && b <= 0 && cc <= 0)) px(x, y, c);
        }
}

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++) px(i, j, c);
}

/* tiny 5x7 digits for "12.24" */
static const uint8_t DIGITS[10][7] = {
    {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
    {0x0E,0x11,0x01,0x06,0x08,0x10,0x1F}, {0x0E,0x11,0x01,0x06,0x01,0x11,0x0E},
    {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},
    {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}, {0x1F,0x01,0x02,0x04,0x08,0x08,0x08},
    {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C},
};

static void draw_text(int x, int y, int scale, uint16_t c, const char *s)
{
    for (int i = 0; s[i]; i++) {
        if (s[i] == '.') {
            fill_rect(x, y + 6 * scale, scale, scale, c);
            x += 2 * scale;
            continue;
        }
        if (s[i] == ':') {
            fill_rect(x, y + 2 * scale, scale, scale, c);
            fill_rect(x, y + 5 * scale, scale, scale, c);
            x += 2 * scale;
            continue;
        }
        const uint8_t *g = DIGITS[s[i] - '0'];
        for (int row = 0; row < 7; row++)
            for (int col = 0; col < 5; col++)
                if (g[row] & (1 << (4 - col)))
                    fill_rect(x + col * scale, y + row * scale, scale, scale, c);
        x += 6 * scale;
    }
}

static uint32_t lcg(uint32_t *st) { *st = *st * 1664525u + 1013904223u; return *st >> 16; }
static volatile int s_is_day = 0;
static volatile int s_day_override = -1; /* -1 auto, 0 force night, 1 force day (BOOT short press) */
static volatile int s_meteor_trigger = 0; /* BOOT double press */
static volatile int s_provision_request = 0; /* BOOT long press */
/* meteor parameters, configurable on the WiFi settings page, stored in NVS */
static volatile int s_meteor_presets = 10;      /* 1..10 preset positions in use */
static volatile int s_shower_interval_min = 5;  /* minutes between meteor showers */
static volatile int s_shower_min = 3;           /* meteors per shower, min */
static volatile int s_shower_max = 5;           /* meteors per shower, max */
static volatile int s_hand_start_color = 0;     /* palette index for 0:00 hour, 0..11, no red */

static void draw_thick_line(int x0, int y0, int x1, int y1, int r, uint16_t c);
static void render_scene(int frame)
{
    memcpy(s_fb, s_is_day ? BG_DAY : BG_NIGHT, LCD_W * LCD_H * sizeof(uint16_t));
    if (s_is_day) {
        /* a small bird flies across every ~9 seconds */
        int cycle = frame % 130;
        if (cycle < 55) {
            int bx = -12 + cycle * 5;
            int by = 58 + (int)(sin(cycle * 0.35) * 5);
            uint16_t bird = RGB565(50, 110, 190);
            fill_circle(bx, by, 4, bird);
            fill_circle(bx + 6, by - 2, 3, bird);
            px(bx + 10, by - 2, RGB565(255, 170, 50));
            int flap = (frame / 3) % 2 ? -5 : 3;
            draw_thick_line(bx - 2, by, bx - 10, by + flap, 1, bird);
            draw_thick_line(bx - 2, by, bx - 9, by - flap, 1, bird);
        }
    } else {
        /* meteors: 10 preset start positions, random pick each time;
         * a shower of s_shower_min..s_shower_max meteors every
         * s_shower_interval_min minutes, staggered one after another */
        static const struct { int x, y; } presets[10] = {
            {205, 28}, {175, 18}, {225, 55}, {150, 30}, {195, 70},
            {120, 16}, {215, 95}, {165, 52}, {235, 35}, {140, 62},
        };
        static struct { double start; int preset; } active[12];
        static int active_n = 0;
        static double next_single = 0, next_shower = 0;
        static uint32_t rng = 246813579u;
        double now_s = esp_timer_get_time() / 1000000.0;
        if (next_shower == 0) next_shower = now_s + s_shower_interval_min * 60.0;
        if (s_meteor_trigger) { s_meteor_trigger = 0; next_shower = now_s; }
        if (now_s >= next_shower) {
            int span = s_shower_max - s_shower_min;
            int count = s_shower_min + (span > 0 ? (int)(lcg(&rng) % (span + 1)) : 0);
            for (int i = 0; i < count && active_n < 12; i++) {
                active[active_n].start = now_s + i * 0.55;
                active[active_n].preset = lcg(&rng) % s_meteor_presets;
                active_n++;
            }
            next_shower = now_s + s_shower_interval_min * 60.0;
            ESP_LOGI(TAG, "meteor shower: %d meteors", count);
        } else if (now_s >= next_single) {
            if (active_n < 12) {
                active[active_n].start = now_s;
                active[active_n].preset = lcg(&rng) % s_meteor_presets;
                active_n++;
            }
            next_single = now_s + 9 + (lcg(&rng) % 7);
        }
        for (int i = 0; i < active_n; i++) {
            double age = now_s - active[i].start;
            if (age < 0) continue;
            if (age > 1.4) { active[i] = active[--active_n]; i--; continue; }
            double t = age / 1.4;
            int mx = presets[active[i].preset].x - (int)(95 * t);
            int my = presets[active[i].preset].y + (int)(62 * t);
            for (int j = 0; j < 14; j++) {
                fill_circle(mx + j * 3, my - j * 2, j < 3 ? 2 : 1,
                            j < 4 ? COL_WHITE : RGB565(170, 200, 255));
            }
        }
        /* gentle twinkling stars */
        uint32_t st = 13579u;
        for (int i = 0; i < 40; i++) {
            int x = lcg(&st) % LCD_W, y = lcg(&st) % 190;
            if (((frame / 7) + i) % 5 == 0) px(x, y, COL_WHITE);
        }
    }
}


/* ---- clock overlay ---- */
static volatile int s_time_synced = 0;
/* 0=provisioning AP, 1=connecting, 2=synced, 3=failed */
static volatile int s_wifi_state = 0;

#define INIT_HOUR 22
#define INIT_MIN  6
#define INIT_SEC  0
static int64_t s_boot_us = 0;

static void draw_thick_line(int x0, int y0, int x1, int y1, int r, uint16_t c)
{
    int dx = x1 - x0, dy = y1 - y0;
    int steps = (abs(dx) > abs(dy) ? abs(dx) : abs(dy));
    if (steps == 0) steps = 1;
    for (int i = 0; i <= steps; i++)
        fill_circle(x0 + dx * i / steps, y0 + dy * i / steps, r, c);
}

static void draw_clock(void)
{
    int hh, mm, ss;
    if (!s_time_synced && time(NULL) > 1735689600) { /* SNTP synced in background */
        s_time_synced = 1; s_wifi_state = 2;
    }
    if (s_time_synced) {
        time_t now = time(NULL);
        struct tm tmv;
        localtime_r(&now, &tmv);
        hh = tmv.tm_hour; mm = tmv.tm_min; ss = tmv.tm_sec;
    } else {
        int64_t elapsed_s = (esp_timer_get_time() - s_boot_us) / 1000000;
        int total = INIT_HOUR * 3600 + INIT_MIN * 60 + INIT_SEC + (int)elapsed_s;
        hh = (total / 3600) % 24; mm = (total / 60) % 60; ss = total % 60;
    }
    /* Shanghai sunrise/sunset (NOAA approximation, lat 31.23 lon 121.47) */
    {
        struct tm tmv2; time_t now2 = time(NULL);
        if (s_time_synced) localtime_r(&now2, &tmv2);
        else { memset(&tmv2, 0, sizeof(tmv2)); tmv2.tm_yday = 358; }
        double gamma = 2 * M_PI / 365.0 * (tmv2.tm_yday - 1 + (hh - 12) / 24.0);
        double eqtime = 229.18 * (0.000075 + 0.001868 * cos(gamma) - 0.032077 * sin(gamma)
                        - 0.014615 * cos(2 * gamma) - 0.040849 * sin(2 * gamma));
        double decl = 0.006918 - 0.399912 * cos(gamma) + 0.070257 * sin(gamma)
                    - 0.006758 * cos(2 * gamma) + 0.000907 * sin(2 * gamma)
                    - 0.002697 * cos(3 * gamma) + 0.00148 * sin(3 * gamma);
        double lat = 31.23 * M_PI / 180.0;
        double cos_ha = cos(90.833 * M_PI / 180.0) / (cos(lat) * cos(decl)) - tan(lat) * tan(decl);
        if (cos_ha < -1) cos_ha = -1;
        if (cos_ha > 1) cos_ha = 1;
        double ha_deg = acos(cos_ha) * 180.0 / M_PI;
        double sunrise = 720 - 4 * (121.47 + ha_deg) - eqtime + 480;
        double sunset  = 720 - 4 * (121.47 - ha_deg) - eqtime + 480;
        double now_min = hh * 60 + mm;
        s_is_day = (now_min >= sunrise && now_min < sunset) ? 1 : 0;
        if (s_day_override >= 0) s_is_day = s_day_override;
    }
    const int cx = 120, cy = 120;

    double ha = ((hh % 12) + mm / 60.0) * 30.0 * M_PI / 180.0;
    double ma = (mm + ss / 60.0) * 6.0 * M_PI / 180.0;
    double sa = ss * 6.0 * M_PI / 180.0;
    /* 12 hand colours (no red: red is reserved for the second hand).
     * One colour per hour/animal: 0 rat white, 1 ox green, 2 tiger orange,
     * 3 rabbit pink, 4 dragon cyan, 5 snake lime, 6 horse brown,
     * 7 goat yellow, 8 monkey gold, 9 rooster blue, 10 dog grey, 11 pig magenta.
     * s_hand_start_color rotates which colour the 0:00 hour starts with. */
    static const uint16_t palette[12] = {
        RGB565(255,255,255), RGB565(60,200,90), RGB565(255,140,30),
        RGB565(255,150,200), RGB565(40,200,220), RGB565(150,220,60),
        RGB565(170,110,60), RGB565(250,220,90), RGB565(240,180,40),
        RGB565(70,130,255), RGB565(170,180,195), RGB565(220,80,200),
    };
    int cur_animal = (hh + 11) % 12; /* 1-2h rat, 2-3h ox, ..., 12-1h pig */
    uint16_t hand_col = palette[(cur_animal + s_hand_start_color) % 12];
    /* zodiac animal sprites with alpha: current hour 100%, others 50%,
     * no circles or badges around the heads */
    {
        for (int i = 0; i < 12; i++) {
            double aa = i * 30.0 * M_PI / 180.0;
            int ax = cx + (int)(sin(aa) * 100), ay = cy - (int)(cos(aa) * 100);
            int animal = (i + 11) % 12; /* rat at 1, ox at 2, ..., pig at 12 */
            if (i == hh % 12) {
                /* current animal moved to minute-hand tip; its scale
                 * position shows the hour number in the hand colour */
                char num[3];
                int hour_num = i == 0 ? 12 : i;
                if (hour_num >= 10) { num[0] = '1'; num[1] = '0' + hour_num - 10; num[2] = 0; }
                else { num[0] = '0' + hour_num; num[1] = 0; }
                /* translucent white disc behind the digit */
                for (int y = -20; y <= 20; y++)
                    for (int x = -20; x <= 20; x++) {
                        if (x * x + y * y > 20 * 20) continue;
                        int dx = ax + x, dy = ay + y;
                        if (dx < 0 || dx > 239 || dy < 0 || dy > 239) continue;
                        uint16_t dcol = s_fb[dy * 240 + dx];
                        int alpha = 128; /* ~50% white, less transparent */
                        int r = (31 * alpha + ((dcol >> 11) & 31) * (255 - alpha)) / 255;
                        int g = (63 * alpha + ((dcol >> 5) & 63) * (255 - alpha)) / 255;
                        int b = (31 * alpha + (dcol & 31) * (255 - alpha)) / 255;
                        px(dx, dy, (uint16_t)((r << 11) | (g << 5) | b));
                    }
                int tw = (hour_num >= 10 ? 11 : 5) * 3;
                draw_text(ax - tw / 2 + 1, ay - 10 + 1, 3, RGB565(20,24,40), num);
                draw_text(ax - tw / 2, ay - 10, 3, hand_col, num);
                continue;
            }
            int dst = 38;
            const uint16_t *spr = s_is_day ? SPRITES_DAY[animal] : SPRITES_NIGHT[animal];
            const uint8_t *alp = s_is_day ? SPRITES_DAY_ALPHA[animal] : SPRITES_NIGHT_ALPHA[animal];
            for (int y = 0; y < dst; y++)
                for (int x = 0; x < dst; x++) {
                    int sx = x * SPRITE_SIZE / dst, sy = y * SPRITE_SIZE / dst;
                    int alpha = alp[sy * SPRITE_SIZE + sx];
                    if (alpha == 0) continue;
                    int dx = ax - dst / 2 + x, dy = ay - dst / 2 + y;
                    if (dx < 0 || dx > 239 || dy < 0 || dy > 239) continue;
                    uint16_t src = spr[sy * SPRITE_SIZE + sx];
                    if (alpha == 255) { px(dx, dy, src); continue; }
                    uint16_t dcol = s_fb[dy * 240 + dx];
                    int r = (((src >> 11) & 31) * alpha + ((dcol >> 11) & 31) * (255 - alpha)) / 255;
                    int g = (((src >> 5) & 63) * alpha + ((dcol >> 5) & 63) * (255 - alpha)) / 255;
                    int b = ((src & 31) * alpha + (dcol & 31) * (255 - alpha)) / 255;
                    px(dx, dy, (uint16_t)((r << 11) | (g << 5) | b));
                }
        }
    }
    draw_thick_line(cx, cy, cx + (int)(sin(ha) * 56), cy - (int)(cos(ha) * 56), 5, RGB565(20,24,40));
    draw_thick_line(cx, cy, cx + (int)(sin(ma) * 84), cy - (int)(cos(ma) * 84), 4, RGB565(20,24,40));
    draw_thick_line(cx, cy, cx + (int)(sin(ha) * 56), cy - (int)(cos(ha) * 56), 3, hand_col);
    draw_thick_line(cx, cy, cx + (int)(sin(ma) * 84), cy - (int)(cos(ma) * 84), 2, hand_col);
    draw_thick_line(cx - (int)(sin(sa) * 18), cy + (int)(cos(sa) * 18),
                    cx + (int)(sin(sa) * 96), cy - (int)(cos(sa) * 96), 1, COL_RED);
    /* current hour's animal avatar at the minute-hand tip */
    {
        int tx = cx + (int)(sin(ma) * 80), ty = cy - (int)(cos(ma) * 80);
        int dst = 38;
        const uint16_t *spr = s_is_day ? SPRITES_DAY[cur_animal] : SPRITES_NIGHT[cur_animal];
        const uint8_t *alp = s_is_day ? SPRITES_DAY_ALPHA[cur_animal] : SPRITES_NIGHT_ALPHA[cur_animal];
        for (int y = 0; y < dst; y++)
            for (int x = 0; x < dst; x++) {
                int sx = x * SPRITE_SIZE / dst, sy = y * SPRITE_SIZE / dst;
                int alpha = alp[sy * SPRITE_SIZE + sx];
                if (alpha == 0) continue;
                int dx = tx - dst / 2 + x, dy = ty - dst / 2 + y;
                if (dx < 0 || dx > 239 || dy < 0 || dy > 239) continue;
                uint16_t src = spr[sy * SPRITE_SIZE + sx];
                if (alpha == 255) { px(dx, dy, src); continue; }
                uint16_t dcol = s_fb[dy * 240 + dx];
                int r = (((src >> 11) & 31) * alpha + ((dcol >> 11) & 31) * (255 - alpha)) / 255;
                int g = (((src >> 5) & 63) * alpha + ((dcol >> 5) & 63) * (255 - alpha)) / 255;
                int b = ((src & 31) * alpha + (dcol & 31) * (255 - alpha)) / 255;
                px(dx, dy, (uint16_t)((r << 11) | (g << 5) | b));
            }
    }
    /* WiFi/time-sync status light at the centre hub where hands cross:
     * orange=waiting for provisioning, blue=connecting, green=synced, red=failed */
    uint16_t dot = s_wifi_state == 2 ? RGB565(40, 220, 90) :
                   s_wifi_state == 1 ? RGB565(60, 160, 255) :
                   s_wifi_state == 3 ? COL_RED : RGB565(255, 150, 40);
    fill_circle(cx, cy, 6, COL_GOLD);
    fill_circle(cx, cy, 4, dot);

}

/* ---- WiFi provisioning + NTP ---- */
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_netif_sntp.h"
#include "esp_sntp.h"
#include <time.h>

static EventGroupHandle_t s_wifi_eg = NULL;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1
static int s_retry = 0;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
        ESP_LOGW(TAG, "STA disconnected, reason=%d retry=%d", ev ? ev->reason : -1, s_retry);
        if (s_retry++ < 12) esp_wifi_connect();
        else xEventGroupSetBits(s_wifi_eg, WIFI_FAIL_BIT);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        s_retry = 0;
        xEventGroupSetBits(s_wifi_eg, WIFI_CONNECTED_BIT);
    }
}

static bool load_creds(char *ssid, size_t ssid_len, char *pass, size_t pass_len)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READONLY, &h) != ESP_OK) return false;
    esp_err_t e1 = nvs_get_str(h, "ssid", ssid, &ssid_len);
    esp_err_t e2 = nvs_get_str(h, "pass", pass, &pass_len);
    nvs_close(h);
    return e1 == ESP_OK && ssid[0] && e2 == ESP_OK;
}

static void save_creds(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid);
        nvs_set_str(h, "pass", pass);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void load_meteor_params(void)
{
    nvs_handle_t h;
    if (nvs_open("meteor", NVS_READONLY, &h) != ESP_OK) return;
    int32_t v;
    if (nvs_get_i32(h, "presets", &v) == ESP_OK && v >= 1 && v <= 10) s_meteor_presets = v;
    if (nvs_get_i32(h, "interval", &v) == ESP_OK && v >= 1 && v <= 120) s_shower_interval_min = v;
    if (nvs_get_i32(h, "smin", &v) == ESP_OK && v >= 1 && v <= 10) s_shower_min = v;
    if (nvs_get_i32(h, "smax", &v) == ESP_OK && v >= 1 && v <= 10) s_shower_max = v;
    if (s_shower_max < s_shower_min) s_shower_max = s_shower_min;
    if (nvs_get_i32(h, "handcol", &v) == ESP_OK && v >= 0 && v <= 11) s_hand_start_color = v;
    nvs_close(h);
}

static void save_meteor_params(void)
{
    nvs_handle_t h;
    if (nvs_open("meteor", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "presets", s_meteor_presets);
        nvs_set_i32(h, "interval", s_shower_interval_min);
        nvs_set_i32(h, "smin", s_shower_min);
        nvs_set_i32(h, "smax", s_shower_max);
        nvs_set_i32(h, "handcol", s_hand_start_color);
        nvs_commit(h);
        nvs_close(h);
    }
}

static int form_int(const char *body, const char *key, int def, int lo, int hi)
{
    char pat[24]; snprintf(pat, sizeof(pat), "%s=", key);
    const char *p = strstr(body, pat);
    if (!p) return def;
    int v = atoi(p + strlen(pat));
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    return v;
}

static void apply_meteor_form(const char *body)
{
    s_meteor_presets = form_int(body, "presets", s_meteor_presets, 1, 10);
    s_shower_interval_min = form_int(body, "interval", s_shower_interval_min, 1, 120);
    s_shower_min = form_int(body, "smin", s_shower_min, 1, 10);
    s_shower_max = form_int(body, "smax", s_shower_max, 1, 10);
    if (s_shower_max < s_shower_min) s_shower_max = s_shower_min;
    s_hand_start_color = form_int(body, "handcol", s_hand_start_color, 0, 11);
    save_meteor_params();
    ESP_LOGI(TAG, "meteor params: presets=%d interval=%dmin shower=%d-%d",
             s_meteor_presets, s_shower_interval_min, s_shower_min, s_shower_max);
}

static void url_decode(char *dst, const char *src, size_t dst_len)
{
    size_t o = 0;
    for (size_t i = 0; src[i] && o + 1 < dst_len; i++) {
        if (src[i] == '%' && src[i+1] && src[i+2]) {
            char hex[3] = {src[i+1], src[i+2], 0};
            dst[o++] = (char)strtol(hex, NULL, 16);
            i += 2;
        } else if (src[i] == '+') dst[o++] = ' ';
        else dst[o++] = src[i];
    }
    dst[o] = 0;
}

static esp_err_t root_get(httpd_req_t *req)
{
    static char html[3400];
    snprintf(html, sizeof(html),
        "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
        "<title>圆屏时钟设置</title><body style='font-family:sans-serif;max-width:420px;margin:40px auto;padding:0 16px'>"
        "<h2>圆屏时钟 WiFi 设置</h2><form method=POST action=/save>"
        "<p>WiFi 名称<br><input name=ssid value='POS' style='width:100%%;padding:10px;font-size:16px'></p>"
        "<p>WiFi 密码<br><input name=pass type=password style='width:100%%;padding:10px;font-size:16px'></p>"
        "<button style='width:100%%;padding:12px;font-size:16px'>保存并重启</button></form>"
        "<hr style='margin:28px 0'><h3>流星设置（夜晚）</h3>"
        "<form method=POST action=/meteor>"
        "<p>流星预设位置数量（1-10）<br><input name=presets type=number min=1 max=10 value=%d style='width:100%%;padding:10px;font-size:16px'></p>"
        "<p>流星雨爆发间隔（分钟）<br><input name=interval type=number min=1 max=120 value=%d style='width:100%%;padding:10px;font-size:16px'></p>"
        "<p>每次流星雨流星数量：最少 <input name=smin type=number min=1 max=10 value=%d style='width:70px;padding:8px;font-size:16px'>"
        " 最多 <input name=smax type=number min=1 max=10 value=%d style='width:70px;padding:8px;font-size:16px'></p>"
        "<p>时针/分针起始颜色（0 点时段的颜色，之后每小时按生肖顺序轮换；秒针固定红色）<br>"
        "<select name=handcol style='width:100%%;padding:10px;font-size:16px'>"
        "<option value=0 %s>白色</option><option value=1 %s>绿色</option><option value=2 %s>橙色</option>"
        "<option value=3 %s>粉色</option><option value=4 %s>青色</option><option value=5 %s>黄绿色</option>"
        "<option value=6 %s>棕色</option><option value=7 %s>黄色</option><option value=8 %s>金色</option>"
        "<option value=9 %s>蓝色</option><option value=10 %s>灰色</option><option value=11 %s>玫红色</option>"
        "</select></p>"
        "<button style='width:100%%;padding:12px;font-size:16px'>保存流星与指针设置</button></form>"
        "<hr style='margin:28px 0'><h3>连不上 WiFi？直接用手机时间对时</h3>"
        "<form method=POST action=/time onsubmit=\"document.getElementById('epoch').value=Math.floor(Date.now()/1000)\">"
        "<input type=hidden name=epoch id=epoch>"
        "<button style='width:100%%;padding:12px;font-size:16px'>用手机时间对时</button></form></body>",
        s_meteor_presets, s_shower_interval_min, s_shower_min, s_shower_max,
        s_hand_start_color==0?"selected":"", s_hand_start_color==1?"selected":"",
        s_hand_start_color==2?"selected":"", s_hand_start_color==3?"selected":"",
        s_hand_start_color==4?"selected":"", s_hand_start_color==5?"selected":"",
        s_hand_start_color==6?"selected":"", s_hand_start_color==7?"selected":"",
        s_hand_start_color==8?"selected":"", s_hand_start_color==9?"selected":"",
        s_hand_start_color==10?"selected":"", s_hand_start_color==11?"selected":"");
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t meteor_post(httpd_req_t *req)
{
    char body[256] = {0};
    int n = httpd_req_recv(req, body, sizeof(body) - 1);
    if (n <= 0) return ESP_FAIL;
    body[n] = 0;
    apply_meteor_form(body);
    const char *ok = "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><body style='font-family:sans-serif;text-align:center;margin-top:60px;padding:0 16px'><h2>流星设置已保存 ✅</h2><p>今晚就能看到效果，流星雨按新间隔爆发。</p></body>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, ok, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t time_post(httpd_req_t *req)
{
    char body[128] = {0};
    int n = httpd_req_recv(req, body, sizeof(body) - 1);
    if (n <= 0) return ESP_FAIL;
    body[n] = 0;
    char *ep = strstr(body, "epoch=");
    long long epoch = ep ? strtoll(ep + 6, NULL, 10) : 0;
    if (epoch < 1735689600LL) return ESP_FAIL; /* before 2025: bogus */
    setenv("TZ", "CST-8", 1);
    tzset();
    struct timeval tv = {.tv_sec = (time_t)epoch, .tv_usec = 0};
    settimeofday(&tv, NULL);
    s_time_synced = 1;
    s_wifi_state = 2;
    ESP_LOGI(TAG, "time set from phone: %lld", epoch);
    const char *ok = "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><body style='font-family:sans-serif;text-align:center;margin-top:60px;padding:0 16px'><h2>对时成功 ✅</h2><p>看看圆屏，指针应该已经跳到当前时间，底部小圆点变绿。</p></body>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, ok, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t save_post(httpd_req_t *req)
{
    char body[256] = {0};
    int n = httpd_req_recv(req, body, sizeof(body) - 1);
    if (n <= 0) return ESP_FAIL;
    body[n] = 0;
    char ssid[33] = {0}, pass[65] = {0};
    char *sp = strstr(body, "ssid=");
    char *pp = strstr(body, "pass=");
    if (sp) { char tmp[128] = {0}; sscanf(sp + 5, "%127[^&]", tmp); url_decode(ssid, tmp, sizeof(ssid)); }
    if (pp) { char tmp[192] = {0}; sscanf(pp + 5, "%191[^&]", tmp); url_decode(pass, tmp, sizeof(pass)); }
    if (!ssid[0]) strcpy(ssid, "POS");
    save_creds(ssid, pass);
    const char *ok = "<!doctype html><meta charset=utf-8><body style='font-family:sans-serif;text-align:center;margin-top:60px'><h2>已保存，时钟正在重启联网…</h2></body>";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_send(req, ok, HTTPD_RESP_USE_STRLEN);
    vTaskDelay(pdMS_TO_TICKS(800));
    esp_restart();
    return ESP_OK;
}

static void start_http_server(void)
{
    static httpd_handle_t server = NULL;
    if (server) return;
    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    if (httpd_start(&server, &hcfg) == ESP_OK) {
        httpd_uri_t root = {.uri = "/", .method = HTTP_GET, .handler = root_get};
        httpd_uri_t save = {.uri = "/save", .method = HTTP_POST, .handler = save_post};
        httpd_uri_t timeset = {.uri = "/time", .method = HTTP_POST, .handler = time_post};
        httpd_uri_t meteor = {.uri = "/meteor", .method = HTTP_POST, .handler = meteor_post};
        httpd_register_uri_handler(server, &root);
        httpd_register_uri_handler(server, &save);
        httpd_register_uri_handler(server, &timeset);
        httpd_register_uri_handler(server, &meteor);
        ESP_LOGI(TAG, "settings page up");
    }
}

static void start_provisioning_ap(void)
{
    s_wifi_state = 0;
    ESP_LOGI(TAG, "starting provisioning AP GC9A01-Clock, open http://192.168.4.1");
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    wifi_config_t ap = {0};
    strcpy((char *)ap.ap.ssid, "GC9A01-Clock");
    ap.ap.ssid_len = strlen("GC9A01-Clock");
    ap.ap.channel = 1;
    ap.ap.max_connection = 4;
    ap.ap.authmode = WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());

    start_http_server();
}

static bool connect_sta_and_sync(const char *ssid, const char *pass)
{
    s_wifi_eg = xEventGroupCreate();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));
    wifi_config_t sta = {0};
    strncpy((char *)sta.sta.ssid, ssid, sizeof(sta.sta.ssid) - 1);
    strncpy((char *)sta.sta.password, pass, sizeof(sta.sta.password) - 1);
    sta.sta.threshold.authmode = pass[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    sta.sta.pmf_cfg.capable = true;   /* needed for WPA3 / WPA2-WPA3 mixed APs */
    sta.sta.pmf_cfg.required = false;
    sta.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    s_retry = 0;
    s_wifi_state = 1;
    ESP_LOGI(TAG, "connecting to SSID '%s'", ssid);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
    wifi_country_t country = {.cc = "CN", .schan = 1, .nchan = 13, .policy = WIFI_COUNTRY_POLICY_MANUAL};
    esp_wifi_set_country(&country);
    EventBits_t bits = xEventGroupWaitBits(s_wifi_eg, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE, pdMS_TO_TICKS(40000));
    if (!(bits & WIFI_CONNECTED_BIT)) {
        ESP_LOGW(TAG, "WiFi connect failed");
        s_wifi_state = 3;
        return false;
    }
    ESP_LOGI(TAG, "WiFi connected, syncing NTP");
    start_http_server();
    setenv("TZ", "CST-8", 1);
    tzset();
    esp_sntp_config_t sntp_cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG_MULTIPLE(
        4, ESP_SNTP_SERVER_LIST("ntp.aliyun.com", "ntp.tencent.com",
                                "cn.pool.ntp.org", "pool.ntp.org"));
    esp_netif_sntp_init(&sntp_cfg);
    for (int i = 0; i < 12; i++) {
        if (esp_netif_sntp_sync_wait(pdMS_TO_TICKS(10000)) == ESP_OK) break;
        ESP_LOGW(TAG, "NTP sync retry %d", i + 1);
        if (i == 11) { s_wifi_state = 3; return true; /* stay connected, SNTP keeps retrying in bg */ }
    }
    s_time_synced = 1;
    s_wifi_state = 2;
    time_t now = time(NULL);
    ESP_LOGI(TAG, "time synced: %s", ctime(&now));
    return true;
}

static void wifi_task(void *arg)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    load_meteor_params();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    char ssid[33] = {0}, pass[65] = {0};
    if (load_creds(ssid, sizeof(ssid), pass, sizeof(pass))) {
        if (connect_sta_and_sync(ssid, pass)) {
            vTaskDelete(NULL);
            return;
        }
        /* saved creds did not work: fall back to provisioning so the
         * user can re-enter them without reflashing */
        esp_wifi_stop();
        esp_wifi_deinit();
    }
    start_provisioning_ap();
    vTaskDelete(NULL);
}

static esp_err_t lcd_flush_fb(void)
{
    uint8_t caset[] = {0x00, 0x00, 0x00, LCD_W - 1};
    uint8_t raset[] = {0x00, 0x00, 0x00, LCD_H - 1};
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(s_io, 0x2A, caset, sizeof(caset)), TAG, "CASET");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(s_io, 0x2B, raset, sizeof(raset)), TAG, "RASET");

    /* framebuffer holds native-endian RGB565; swap in place to big-endian
     * for the wire, flush in chunks, then swap back for the next render. */
    for (int i = 0; i < LCD_W * LCD_H; i++)
        s_fb[i] = (uint16_t)((s_fb[i] >> 8) | (s_fb[i] << 8));

    esp_err_t err = ESP_OK;
    for (int y0 = 0; y0 < LCD_H && err == ESP_OK; y0 += CHUNK_ROWS) {
        int rows = (y0 + CHUNK_ROWS <= LCD_H) ? CHUNK_ROWS : (LCD_H - y0);
        err = esp_lcd_panel_io_tx_color(s_io, y0 == 0 ? 0x2C : -1, &s_fb[y0 * LCD_W],
                                        LCD_W * rows * 2);
        if (err == ESP_OK) xSemaphoreTake(s_color_done, portMAX_DELAY);
    }
    for (int i = 0; i < LCD_W * LCD_H; i++)
        s_fb[i] = (uint16_t)((s_fb[i] >> 8) | (s_fb[i] << 8));
    return err;
}

/* BOOT button (GPIO0): short=toggle day/night preview (auto->opposite->auto),
 * double=meteor shower now, long 3s=clear WiFi creds and restart into provisioning */
static void button_task(void *arg)
{
    gpio_config_t io = { .pin_bit_mask = 1ULL << 0, .mode = GPIO_MODE_INPUT,
                         .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&io);
    int prev = 1; int64_t press_us = 0, last_release_us = 0; int pending_single = 0;
    while (1) {
        int level = gpio_get_level(0);
        int64_t now = esp_timer_get_time();
        if (prev == 1 && level == 0) press_us = now;
        if (prev == 0 && level == 1) {
            int64_t held = now - press_us;
            if (held >= 3000000) {
                ESP_LOGI(TAG, "BOOT long press: provisioning");
                s_provision_request = 1;
            } else if (held >= 30000) {
                if (pending_single && now - last_release_us < 400000) {
                    pending_single = 0;
                    if (s_is_day) s_day_override = 0; /* show night so shower is visible */
                    s_meteor_trigger = 1;
                    ESP_LOGI(TAG, "BOOT double press: meteor shower");
                } else {
                    pending_single = 1;
                    last_release_us = now;
                }
            }
        }
        if (pending_single && level == 1 && now - last_release_us >= 400000) {
            pending_single = 0;
            s_day_override = (s_day_override < 0) ? (s_is_day ? 0 : 1) : -1;
            ESP_LOGI(TAG, "BOOT short press: day_override=%d", s_day_override);
        }
        prev = level;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "GC9A01 Christmas Eve scene start, SCL=GPIO%d SDA/MOSI=GPIO%d DC=GPIO%d CS=GPIO%d RST=GPIO%d",
             PIN_SCLK, PIN_MOSI, PIN_DC, PIN_CS, PIN_RST);
    ESP_ERROR_CHECK(lcd_init_panel());

    s_fb = heap_caps_malloc(LCD_W * LCD_H * sizeof(uint16_t), MALLOC_CAP_DMA);
    if (!s_fb) {
        ESP_LOGE(TAG, "framebuffer alloc failed");
        return;
    }

    s_boot_us = esp_timer_get_time();
    xTaskCreate(wifi_task, "wifi", 8192, NULL, 5, NULL);
    xTaskCreate(button_task, "button", 4096, NULL, 5, NULL);
    int frame = 0;
    while (1) {
        if (s_provision_request) {
            nvs_handle_t h;
            if (nvs_open("wifi", NVS_READWRITE, &h) == ESP_OK) {
                nvs_erase_key(h, "ssid");
                nvs_erase_key(h, "pass");
                nvs_commit(h);
                nvs_close(h);
            }
            esp_restart();
        }
        render_scene(frame++);
        draw_clock();
        ESP_ERROR_CHECK(lcd_flush_fb());
        vTaskDelay(pdMS_TO_TICKS(70));
    }
}
