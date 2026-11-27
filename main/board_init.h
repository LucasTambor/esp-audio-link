#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize CoreS3 shared I2C (with 175 ns glitch filter) and isolate onboard rails. */
esp_err_t board_init_i2c_and_rails(void);

/* Initialize M5Stack Module Audio (M144: STM32G030 0x33 + ES8388 0x10 on Config B I2S pins). */
esp_err_t board_init_audio(uint32_t sample_rate_hz, uint8_t bit_depth, int volume_pct, bool analog_bypass);

/* Initialize CoreS3 320x240 ILI9342 LCD + FT6336 touch with esp_lv_adapter (LVGL v9). */
lv_display_t *board_init_display(void);

#ifdef __cplusplus
}
#endif
