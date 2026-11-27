#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_master_bus_handle_t i2c_bus;
    uint8_t codec_i2c_addr_8bit; /* e.g. 0x20 (7-bit 0x10) */
    int i2s_port;
    i2s_std_gpio_config_t pins;
    uint32_t sample_rate_hz;     /* 16000, 32000, 44100, 48000 */
    uint8_t bit_depth;           /* 16 or 24 */
    int dma_desc_num;
    int dma_frame_num;
    int initial_volume_pct;      /* 0..100 */
    float adc_gain_db;           /* Input PGA dB (0.0f = unity) */
    uint32_t i2c_speed_hz;       /* 0 defaults to 50 kHz */
    bool low_drive_strength;     /* 5 mA pad termination on I2S clocks/DOUT */
} es8388_audio_config_t;

esp_err_t es8388_audio_open(const es8388_audio_config_t *cfg);
bool es8388_audio_is_open(void);

/* Reconfigure sample rate (Hz) and bit depth (16 or 24) when streaming is paused. */
esp_err_t es8388_audio_reconfigure(uint32_t sample_rate_hz, uint8_t bit_depth);

/* Blocking full-duplex stereo PCM transfers (packed 2-byte for 16-bit, packed 3-byte for 24-bit). */
esp_err_t es8388_audio_read(void *buf, size_t len_bytes);
esp_err_t es8388_audio_write(const void *buf, size_t len_bytes);

/* Zero-latency ES8388 internal post-PGA analog mixer loopback (DACCONTROL16/17/20). */
esp_err_t es8388_audio_set_analog_bypass(bool enabled);
bool es8388_audio_get_analog_bypass(void);

/* Headphone output volume (0..100) and mute, active in both USB DAC and Analog Bypass modes. */
esp_err_t es8388_audio_set_volume(int volume_pct);
int es8388_audio_get_volume(void);
esp_err_t es8388_audio_set_mute(bool muted);
bool es8388_audio_get_mute(void);

#ifdef __cplusplus
}
#endif
