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

/* Default ES8388 8-bit I2C address when CE pin (pin 26) is tied to AGND (7-bit 0x10). */
#define ES8388_AUDIO_DEFAULT_ADDR_8BIT 0x20U

typedef enum {
    ES8388_OUT_STEREO = 0,    /* Tip = L, Ring1 = R, 0 deg normal phase */
    ES8388_OUT_MONO = 1,      /* (L + R) / 2 mono sum on Tip & Ring1, 0 deg */
    ES8388_OUT_SWAP_LR = 2,   /* Tip = R, Ring1 = L, 0 deg */
    ES8388_OUT_MONO_INVR = 3, /* (L + R) / 2 mono sum with ROUT1 180 deg sleeve-cancel */
} es8388_out_mode_t;

typedef enum {
    ES8388_IN_STEREO = 0,  /* USB L = LIN1 (Tip), USB R = RIN1 (Ring) */
    ES8388_IN_MONO_L = 1,  /* USB L = USB R = LIN1 (Tip / TRRS Mic) */
    ES8388_IN_MONO_R = 2,  /* USB L = USB R = RIN1 (Ring) */
    ES8388_IN_SWAP_LR = 3, /* USB L = RIN1 (Ring), USB R = LIN1 (Tip) */
} es8388_in_ch_t;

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
    uint8_t initial_in_gain_db;  /* 0..24 dB */
    bool initial_bypass;         /* Initial ES8388 post-PGA analog bypass state */
    es8388_out_mode_t out_mode;  /* Output stereo / mono / swap / 180 deg */
    es8388_in_ch_t in_ch;        /* Input stereo / mono-L / mono-R / swap */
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

/* Zero-latency ES8388 internal post-PGA analog mixer monitor (DACCONTROL16/17/20). */
esp_err_t es8388_audio_set_analog_bypass(bool enabled);
bool es8388_audio_get_analog_bypass(void);

/* Output stereo/mono/swap/180-deg routing (DACCONTROL1/6/7). */
esp_err_t es8388_audio_set_output_mode(es8388_out_mode_t mode);
es8388_out_mode_t es8388_audio_get_output_mode(void);

/* Input channel DATSEL routing (ADCCONTROL4[7:6]) and analog PGA gain (0..24 dB, ADCCONTROL1). */
esp_err_t es8388_audio_set_input_channel(es8388_in_ch_t ch);
es8388_in_ch_t es8388_audio_get_input_channel(void);
esp_err_t es8388_audio_set_input_gain_db(uint8_t gain_db);
uint8_t es8388_audio_get_input_gain_db(void);

/* Headphone output volume (0..100) and mute, active in both USB DAC and Analog Monitor modes. */
esp_err_t es8388_audio_set_volume(int volume_pct);
int es8388_audio_get_volume(void);
esp_err_t es8388_audio_set_mute(bool muted);
bool es8388_audio_get_mute(void);

#ifdef __cplusplus
}
#endif
