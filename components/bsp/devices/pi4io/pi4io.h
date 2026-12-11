/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Hiroki Kawakami
 */

#pragma once
#include "bsp_private.h"

typedef enum {
    PI4IO_PIN_MODE_NONE,
    PI4IO_PIN_MODE_INPUT,
    PI4IO_PIN_MODE_OUTPUT,
} pi4io_pin_mode_t;

typedef enum {
    PI4IO_PULL_NONE,
    PI4IO_PULL_UP,
    PI4IO_PULL_DOWN,
} pi4io_pull_t;

typedef struct {
    pi4io_pin_mode_t mode : 2;
    bool initial_value : 1;
    pi4io_pull_t pull : 2;
    bool interrupt : 1;
} pi4io_pin_config_t;

typedef struct pi4io_state *pi4io_t;
typedef struct i2c_master_bus_t *i2c_master_bus_handle_t;

esp_err_t pi4io_init(i2c_master_bus_handle_t i2c_bus, uint8_t address, pi4io_pin_config_t config[8], pi4io_t *pi4io);
esp_err_t pi4io_deinit(pi4io_t pi4io);
esp_err_t pi4io_set_output(pi4io_t pi4io, uint8_t pin, bool value);
/* Change a pin's direction and pull at runtime, leaving the other pins alone.
 *
 * Needed for LCD_RST on the ST7121/ST7123 revisions: M5Stack's reference driver
 * holds the line low as a driven output and then *releases* it to an input with
 * a pull-up. Driving it high instead disturbs the shared I2C bus on those
 * units. The ILI9881C revision is happy with a plain driven high, so both
 * behaviours have to be selectable at runtime rather than fixed in a config
 * table. */
esp_err_t pi4io_set_pin_mode(pi4io_t pi4io, uint8_t pin, pi4io_pin_mode_t mode, bool pull_up);
esp_err_t pi4io_get_input(pi4io_t pi4io, uint8_t pin, bool *value);
esp_err_t pi4io_get_all_inputs(pi4io_t pi4io, uint8_t *value);
/* Read the OUT_SET register back from the chip (not the cached value), so a
 * silently failed write is visible. */
esp_err_t pi4io_get_all_outputs(pi4io_t pi4io, uint8_t *value);
esp_err_t pi4io_get_irq_status(pi4io_t pi4io, uint8_t *status);
