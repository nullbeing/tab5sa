/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Hiroki Kawakami
 */

#pragma once
#include "bsp_private.h"
#include "misc/bsp_display.h"
#include "esp_lcd_st7123.h"

/*
 * MIPI-DSI panel driver.
 *
 * Despite the name this serves both the ST7123 and the ST7121 revisions of the
 * Tab5: the two parts share a command set, and Espressif only ships a driver for
 * the ST7123. Everything that actually differs between them — the init sequence,
 * the video timing and the DSI lane rate — is passed in through this struct, so
 * the driver itself stays panel-agnostic. Leave a field zero to get the ST7123
 * value.
 */
typedef struct {
    int backlight_gpio;
    bsp_size_t size;
    bsp_pixel_format_t pixel_format;
    uint8_t fb_num;

    uint16_t lane_bit_rate_mbps;   /* DSI PHY rate per lane; 0 = 870 */
    uint16_t dpi_clock_freq_mhz;   /* DPI pixel clock; 0 = 75 */
    struct {
        uint16_t hsync_pulse_width, hsync_back_porch, hsync_front_porch;
        uint16_t vsync_pulse_width, vsync_back_porch, vsync_front_porch;
    } video_timing;                /* all zero = ST7123 timing */

    const st7123_lcd_init_cmd_t *init_cmds;  /* NULL = ST7123 sequence */
    uint16_t init_cmds_size;
} st7123_lcd_config_t;

typedef struct st7123_lcd_state *st7123_lcd_t;

BSP_NONNULL(1, 2) esp_err_t st7123_lcd_init(const st7123_lcd_config_t *config, st7123_lcd_t *lcd);
BSP_NONNULL(1) esp_err_t st7123_lcd_deinit(st7123_lcd_t lcd);
BSP_NONNULL(1) esp_err_t st7123_lcd_set_brightness(st7123_lcd_t lcd, int brightness);
BSP_NONNULL(1, 3) esp_err_t st7123_lcd_draw_bitmap(st7123_lcd_t lcd, bsp_rect_t rect, const void *data);
BSP_NONNULL(1) esp_err_t st7123_lcd_flush(st7123_lcd_t lcd, int fb_index);
BSP_NONNULL(1) void **st7123_lcd_get_frame_buffers(st7123_lcd_t lcd);
