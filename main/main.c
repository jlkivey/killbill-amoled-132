/*
 * Kill Bill Trailer Player for Waveshare ESP32-C6-Touch-AMOLED-1.32
 *
 * Hardware: ESP32-C6 + 1.32" AMOLED (466x466, CO5300/SH8601, QSPI)
 * Framework: ESP-IDF v5.5.2
 *
 * Reads pre-compressed JPEG frames (466x466) from a custom flash
 * partition ("video"), decodes at 1/2 scale (233x233, fits in C6's
 * limited SRAM), then nearest-neighbor 2x upscales while pushing
 * to the display for full-screen output.
 *
 * BOOT button cycles display rotation (0/90/180/270).
 * Power hold (GPIO 2) is asserted for battery operation.
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_sh8601.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "jpeg_decoder.h"
#include <stdlib.h>

static const char *TAG = "killbill";

/* ═══════════════════════════════════════════════════
 *  Pin Configuration (ESP32-C6-Touch-AMOLED-1.32)
 * ═══════════════════════════════════════════════════ */
#define PIN_LCD_CS     22
#define PIN_LCD_PCLK   18
#define PIN_LCD_DATA0  19
#define PIN_LCD_DATA1  20
#define PIN_LCD_DATA2  10
#define PIN_LCD_DATA3  11
#define PIN_LCD_RST    21
#define PIN_SYS_POWER   2    /* Power hold for battery operation */
#define PIN_BTN         9    /* BOOT button (active-low) */

/* ═══════════════════════════════════════════════════
 *  Display Geometry
 * ═══════════════════════════════════════════════════ */
#define DISP_W     466
#define DISP_H     466
#define X_OFFSET     6
#define Y_OFFSET     0

/* Half-scale decode dimensions (466/2 = 233) */
#define HALF_W     233
#define HALF_H     233

/* ═══════════════════════════════════════════════════
 *  SPI / Display
 * ═══════════════════════════════════════════════════ */
#define LCD_SPI_HOST   SPI2_HOST
#define LCD_SPI_HZ     (40 * 1000 * 1000)
#define LCD_BPP        16

static esp_lcd_panel_handle_t    panel_handle = NULL;
static esp_lcd_panel_io_handle_t io_handle    = NULL;

/* ═══════════════════════════════════════════════════
 *  Video binary format (matches pack_frames.py)
 * ═══════════════════════════════════════════════════ */
typedef struct __attribute__((packed)) {
    uint32_t frame_count;
    uint16_t frame_width;
    uint16_t frame_height;
    uint16_t fps;
    uint16_t reserved;
} video_header_t;

typedef struct __attribute__((packed)) {
    uint32_t offset;
    uint32_t size;
} frame_index_t;

/* ═══════════════════════════════════════════════════
 *  Display rotation
 * ═══════════════════════════════════════════════════ */
static const uint8_t ROTATION_VALS[] = { 0xC0, 0xA0, 0x00, 0x60 };
static uint8_t rotation_idx = 0;

/* ═══════════════════════════════════════════════════
 *  SH8601 Init Commands (from official Waveshare demo)
 * ═══════════════════════════════════════════════════ */
static const sh8601_lcd_init_cmd_t lcd_init_cmds[] = {
    {0xFE, (uint8_t[]) {0x00}, 1, 0},
    {0xC4, (uint8_t[]) {0x80}, 1, 0},       /* QSPI mode enable */
    {0x3A, (uint8_t[]) {0x55}, 1, 0},       /* RGB565 pixel format */
    {0x35, (uint8_t[]) {0x00}, 1, 0},       /* Tearing effect line ON */
    {0x53, (uint8_t[]) {0x20}, 1, 0},       /* Brightness control enable */
    {0x51, (uint8_t[]) {0xFF}, 1, 0},       /* Max brightness */
    {0x63, (uint8_t[]) {0xFF}, 1, 0},
    {0x2A, (uint8_t[]) {0x00, 0x06, 0x01, 0xD7}, 4, 0},  /* CASET: 6..471 */
    {0x2B, (uint8_t[]) {0x00, 0x00, 0x01, 0xD1}, 4, 0},  /* RASET: 0..465 */
    {0x11, (uint8_t[]) {0x00}, 0, 100},     /* Sleep Out */
    {0x29, (uint8_t[]) {0x00}, 0, 0},       /* Display ON */
};

/* ═══════════════════════════════════════════════════
 *  Display Init (QSPI + SH8601/CO5300)
 * ═══════════════════════════════════════════════════ */
static void lcd_init(void)
{
    ESP_LOGI(TAG, "Initializing QSPI bus...");

    spi_bus_config_t buscfg = {};
    buscfg.sclk_io_num     = PIN_LCD_PCLK;
    buscfg.data0_io_num    = PIN_LCD_DATA0;
    buscfg.data1_io_num    = PIN_LCD_DATA1;
    buscfg.data2_io_num    = PIN_LCD_DATA2;
    buscfg.data3_io_num    = PIN_LCD_DATA3;
    buscfg.max_transfer_sz = DISP_W * DISP_H * LCD_BPP / 8;
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_spi_config_t io_config = {};
    io_config.cs_gpio_num       = PIN_LCD_CS;
    io_config.dc_gpio_num       = -1;
    io_config.spi_mode          = 0;
    io_config.pclk_hz           = LCD_SPI_HZ;
    io_config.trans_queue_depth  = 10;
    io_config.lcd_cmd_bits      = 32;
    io_config.lcd_param_bits    = 8;
    io_config.flags.quad_mode   = true;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(
        (esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_config, &io_handle));

    sh8601_vendor_config_t vendor_config = {};
    vendor_config.init_cmds              = lcd_init_cmds;
    vendor_config.init_cmds_size         = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]);
    vendor_config.flags.use_qspi_interface = 1;

    esp_lcd_panel_dev_config_t panel_config = {};
    panel_config.reset_gpio_num = PIN_LCD_RST;
    panel_config.rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_RGB;
    panel_config.bits_per_pixel = LCD_BPP;
    panel_config.vendor_config  = &vendor_config;

    ESP_ERROR_CHECK(esp_lcd_new_panel_sh8601(io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));

    ESP_LOGI(TAG, "AMOLED initialized (%dx%d, QSPI)", DISP_W, DISP_H);
}

/* Send a command byte + parameter to the SH8601/CO5300 */
static void lcd_send_cmd(uint8_t cmd, const uint8_t *data, size_t len)
{
    uint32_t lcd_cmd = (uint32_t)cmd;
    lcd_cmd <<= 8;
    lcd_cmd |= 0x02 << 24;
    esp_lcd_panel_io_tx_param(io_handle, lcd_cmd, data, len);
}

/* Set rotation via MADCTL register 0x36 */
static void lcd_set_rotation(uint8_t val)
{
    lcd_send_cmd(0x36, &val, 1);
}

/* Set AMOLED brightness via register 0x51 */
static void set_amoled_brightness(uint8_t level)
{
    lcd_send_cmd(0x51, &level, 1);
}

/* Push a rectangle to the display */
static void push_pixels(int x0, int y0, int x1, int y1, const uint16_t *buf)
{
    esp_lcd_panel_draw_bitmap(panel_handle,
        X_OFFSET + x0, Y_OFFSET + y0,
        X_OFFSET + x1, Y_OFFSET + y1,
        buf);
}

/* ═══════════════════════════════════════════════════
 *  Button (debounced, active-low with pull-up)
 * ═══════════════════════════════════════════════════ */
static bool ui_button_pressed(void)
{
    static uint32_t lastMs   = 0;
    static bool     lastLevel = true;
    bool level = (gpio_get_level(PIN_BTN) != 0);
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (level != lastLevel && (now - lastMs) > 30) {
        lastMs    = now;
        lastLevel = level;
        if (!level) return true;
    }
    return false;
}

/* ═══════════════════════════════════════════════════
 *  Main Entry
 * ═══════════════════════════════════════════════════ */
void app_main(void)
{
    ESP_LOGI(TAG, "Kill Bill trailer player starting...");

    /* ── Power hold for battery operation ── */
    gpio_config_t pwr_conf = {
        .pin_bit_mask = (1ULL << PIN_SYS_POWER),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&pwr_conf);
    gpio_set_level(PIN_SYS_POWER, 1);
    ESP_LOGI(TAG, "Power hold latched (GPIO %d)", PIN_SYS_POWER);

    /* ── BOOT button for rotation cycling ── */
    gpio_set_direction(PIN_BTN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_BTN, GPIO_PULLUP_ONLY);

    /* ── Find video partition ── */
    const esp_partition_t *video_part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, 0x06, "video");
    if (!video_part) {
        ESP_LOGE(TAG, "Video partition not found!");
        return;
    }
    ESP_LOGI(TAG, "Video partition: offset=0x%lx size=0x%lx",
             (unsigned long)video_part->address,
             (unsigned long)video_part->size);

    /* ── Read video header ── */
    video_header_t hdr;
    ESP_ERROR_CHECK(esp_partition_read(video_part, 0, &hdr, sizeof(hdr)));
    ESP_LOGI(TAG, "Video: %lu frames, %ux%u, %u fps",
             (unsigned long)hdr.frame_count, hdr.frame_width, hdr.frame_height, hdr.fps);

    if (hdr.frame_count == 0 || hdr.frame_count > 100000 ||
        hdr.frame_width == 0 || hdr.frame_height == 0) {
        ESP_LOGE(TAG, "Invalid video header! Did you flash video.bin?");
        return;
    }

    uint32_t frame_count = hdr.frame_count;
    uint32_t target_fps = hdr.fps;
    uint32_t frame_period_us = 1000000 / target_fps;

    /* ── Read frame index table ── */
    size_t idx_size = frame_count * sizeof(frame_index_t);
    frame_index_t *frame_idx = heap_caps_malloc(idx_size, MALLOC_CAP_DEFAULT);
    if (!frame_idx) {
        ESP_LOGE(TAG, "Failed to allocate frame index (%u bytes)", (unsigned)idx_size);
        return;
    }
    ESP_ERROR_CHECK(esp_partition_read(video_part, sizeof(video_header_t),
                                       frame_idx, idx_size));

    /* ── Allocate buffers ── */
    /* Half-scale decode buffer (233x233 RGB565 = ~106KB, fits in C6 SRAM) */
    size_t half_fb_size = HALF_W * HALF_H * sizeof(uint16_t);
    uint16_t *half_fb = heap_caps_malloc(half_fb_size, MALLOC_CAP_DEFAULT);
    if (!half_fb) {
        ESP_LOGE(TAG, "Failed to allocate half framebuffer (%u bytes)", (unsigned)half_fb_size);
        return;
    }
    ESP_LOGI(TAG, "Half framebuffer: %u bytes (%dx%d)", (unsigned)half_fb_size, HALF_W, HALF_H);

    /* JPEG input buffer (max compressed frame size) */
    uint32_t max_jpeg_size = 0;
    for (uint32_t i = 0; i < frame_count; i++) {
        if (frame_idx[i].size > max_jpeg_size) max_jpeg_size = frame_idx[i].size;
    }
    uint8_t *jpeg_buf = heap_caps_malloc(max_jpeg_size, MALLOC_CAP_DEFAULT);
    if (!jpeg_buf) {
        ESP_LOGE(TAG, "Failed to allocate JPEG buffer (%lu bytes)", (unsigned long)max_jpeg_size);
        return;
    }
    ESP_LOGI(TAG, "JPEG buffer: %lu bytes (max frame)", (unsigned long)max_jpeg_size);

    /* Line buffer for 2x upscaled rows: 2 rows of 466 pixels */
    uint16_t *line_buf = heap_caps_malloc(DISP_W * 2 * sizeof(uint16_t), MALLOC_CAP_DMA);
    if (!line_buf) {
        ESP_LOGE(TAG, "Failed to allocate line buffer");
        return;
    }

    /* Print free heap */
    ESP_LOGI(TAG, "Free heap: %lu bytes", (unsigned long)esp_get_free_heap_size());

    /* ── Init display ── */
    lcd_init();
    lcd_set_rotation(ROTATION_VALS[rotation_idx]);
    set_amoled_brightness(255);

    ESP_LOGI(TAG, "Starting playback (%lu frames, full-screen 2x upscale)", (unsigned long)frame_count);

    /* ── Playback loop ── */
    uint32_t frame_num = 0;
    uint32_t fps_count = 0;
    int64_t  fps_timer = esp_timer_get_time();
    int      decode_errors = 0;

    while (1) {
        /* ── Button: cycle rotation ── */
        if (ui_button_pressed()) {
            rotation_idx = (rotation_idx + 1) % 4;
            lcd_set_rotation(ROTATION_VALS[rotation_idx]);
            ESP_LOGI(TAG, "Rotation: %d deg (MADCTL=0x%02X)",
                     rotation_idx * 90, ROTATION_VALS[rotation_idx]);
        }

        int64_t frame_start = esp_timer_get_time();

        /* Read compressed JPEG from flash */
        uint32_t f_offset = frame_idx[frame_num].offset;
        uint32_t f_size   = frame_idx[frame_num].size;
        ESP_ERROR_CHECK(esp_partition_read(video_part, f_offset, jpeg_buf, f_size));

        /* Decode JPEG at 1/2 scale → 233x233 RGB565 */
        esp_jpeg_image_cfg_t jpeg_cfg = {
            .indata      = jpeg_buf,
            .indata_size = f_size,
            .outbuf      = (uint8_t *)half_fb,
            .outbuf_size = half_fb_size,
            .out_format  = JPEG_IMAGE_FORMAT_RGB565,
            .out_scale   = JPEG_IMAGE_SCALE_1_2,
            .flags       = { .swap_color_bytes = 1 },
        };
        esp_jpeg_image_output_t jpeg_out;
        esp_err_t err = esp_jpeg_decode(&jpeg_cfg, &jpeg_out);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "JPEG decode failed (frame %lu): %s",
                     (unsigned long)frame_num, esp_err_to_name(err));
            decode_errors++;
            goto next_frame;
        }

        /* 2x nearest-neighbor upscale and push to display.
         * For each source row, expand 233 → 466 pixels (double each),
         * then push the same expanded row twice (2x height). */
        {
            uint16_t decoded_w = jpeg_out.width;
            uint16_t decoded_h = jpeg_out.height;

            for (int sy = 0; sy < decoded_h; sy++) {
                uint16_t *src_row = &half_fb[sy * decoded_w];
                uint16_t *dst_row0 = &line_buf[0];
                uint16_t *dst_row1 = &line_buf[DISP_W];

                /* Expand row: each source pixel → 2 destination pixels */
                for (int sx = 0; sx < decoded_w; sx++) {
                    uint16_t px = src_row[sx];
                    int dx = sx * 2;
                    dst_row0[dx]     = px;
                    dst_row0[dx + 1] = px;
                }
                /* Handle last pixel if DISP_W is odd vs decoded_w*2 */
                for (int dx = decoded_w * 2; dx < DISP_W; dx++) {
                    dst_row0[dx] = dst_row0[decoded_w * 2 - 1];
                }

                /* Copy expanded row for the second line */
                memcpy(dst_row1, dst_row0, DISP_W * sizeof(uint16_t));

                /* Push 2 rows at once */
                int dy = sy * 2;
                push_pixels(0, dy, DISP_W, dy + 2, line_buf);
            }
        }

    next_frame:
        frame_num++;
        if (frame_num >= frame_count) {
            frame_num = 0;  /* loop */
            ESP_LOGI(TAG, "Looping video (%d decode errors so far)", decode_errors);
        }

        /* FPS counter */
        fps_count++;
        if (fps_count >= 20) {
            int64_t now = esp_timer_get_time();
            float elapsed = (float)(now - fps_timer) / 1000000.0f;
            ESP_LOGI(TAG, "FPS: %.1f  frame=%lu/%lu  rotation=%d",
                     (float)fps_count / elapsed,
                     (unsigned long)frame_num,
                     (unsigned long)frame_count,
                     rotation_idx * 90);
            fps_count = 0;
            fps_timer = now;
        }

        /* Frame rate limiting */
        int64_t frame_elapsed = esp_timer_get_time() - frame_start;
        int64_t delay_us = (int64_t)frame_period_us - frame_elapsed;
        if (delay_us > 1000) {
            vTaskDelay(pdMS_TO_TICKS(delay_us / 1000));
        } else {
            vTaskDelay(1); /* yield */
        }
    }
}
