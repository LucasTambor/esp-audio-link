#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"
#include "esp_err.h"
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize CoreS3 shared I2C (with 175 ns glitch filter) and isolate onboard rails. */
esp_err_t board_init_i2c_and_rails(void);

/* Initialize M5Stack Module Audio (M144: STM32G030 0x33 + ES8388 0x10 on Config B I2S pins). */
esp_err_t board_init_audio(const app_audio_state_t *cfg, uint8_t hw_bits);

/* Apply runtime M144 jack switch (0x33) and ES8388 input/output routing (0x10) configuration. */
void board_apply_io_config(const app_audio_state_t *cfg);

/* Poll M144 STM32G030 headphone jack insertion sensor (reg 0x20) and update app_config. */
void board_poll_hp_inserted(void);

/* Initialize CoreS3 320x240 ILI9342 LCD + FT6336 touch with esp_lv_adapter (LVGL v9). */
lv_display_t *board_init_display(void);

#ifdef __cplusplus
}
#endif
