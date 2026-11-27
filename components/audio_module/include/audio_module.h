#pragma once

#include <stdbool.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* M5Stack Module Audio (M144) STM32G030 7-bit I2C address and register map */
#define AUDIO_MODULE_I2C_ADDR      0x33
#define AUDIO_MODULE_REG_MIC_BIAS  0x00
#define AUDIO_MODULE_REG_HP_MODE   0x10
#define AUDIO_MODULE_REG_HP_MIC    0x11
#define AUDIO_MODULE_REG_HP_INSERT 0x20

esp_err_t audio_module_init(i2c_master_bus_handle_t bus);
void audio_module_deinit(void);

/* Enable/disable 3.3 V electret bias pull-up on J1 TRS input (false = clean line/instrument input). */
esp_err_t audio_module_set_mic_bias(bool enabled);

/* true = National/OMTP (grounds Ring2 for standard stereo TRS plugs), false = CTIA. */
esp_err_t audio_module_set_hp_omtp(bool omtp);

/* Enable/disable TRRS headset microphone path on J2. */
esp_err_t audio_module_set_headset_mic(bool enabled);

/* Query whether a plug is inserted into J2 headphone jack. */
esp_err_t audio_module_headphone_inserted(bool *inserted);

#ifdef __cplusplus
}
#endif
