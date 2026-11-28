#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "es8388_audio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    USB_LINK_DETACHED = 0,
    USB_LINK_MOUNTED,
    USB_LINK_SUSPENDED,
    USB_LINK_STREAMING,
} usb_link_state_t;

typedef enum {
    APP_HP_JACK_TRS_OMTP = 0, /* 3-pole TRS stereo / 1/4" adapter / OMTP (STM32 0x10 = 1) */
    APP_HP_JACK_CTIA = 1,     /* 4-pole CTIA TRRS headset (STM32 0x10 = 0) */
} app_hp_jack_t;

typedef enum {
    APP_IN_SRC_TRS_LINE = 0, /* J1 clean line / instrument input (0V bias, 0x00=0, 0x11=0) */
    APP_IN_SRC_TRS_MIC = 1,  /* J1 electret condenser mic (+3.3V bias, 0x00=1, 0x11=0) */
    APP_IN_SRC_TRRS_MIC = 2, /* J2 4-pole headset inline mic (0x00=0, 0x11=1) */
} app_in_source_t;

typedef struct {
    uint8_t uac_version;          /* 1 (UAC 1.0) or 2 (UAC 2.0) */
    uint32_t sample_rate_hz;      /* 16000, 32000, 44100, 48000 */
    uint8_t bit_depth;            /* 16 or 24 */
    bool analog_bypass;           /* ES8388 post-PGA hardware monitor mix */
    int volume_pct;               /* 0..100 */
    bool muted;                   /* Output mute */
    app_hp_jack_t hp_jack;        /* Output jack pole wiring (TRS/OMTP vs CTIA) */
    es8388_out_mode_t out_mode;   /* Output routing (stereo / mono / swap / 180 deg) */
    app_in_source_t in_source;    /* Input jack & bias preset */
    es8388_in_ch_t in_ch;         /* Input channel DATSEL map */
    uint8_t in_gain_db;           /* Input PGA gain (0, 6, 12, 18, 24 dB) */
} app_audio_state_t;

esp_err_t app_config_init(void);
void app_config_get(app_audio_state_t *out);

void app_config_set_protocol(uint8_t uac_version, uint32_t sample_rate_hz, uint8_t bit_depth);
void app_config_set_bypass(bool enabled);
void app_config_set_volume(int volume_pct);
void app_config_set_mute(bool muted);

void app_config_set_hp_jack(app_hp_jack_t jack);
void app_config_set_out_mode(es8388_out_mode_t mode);
void app_config_set_in_source(app_in_source_t src);
void app_config_set_in_channel(es8388_in_ch_t ch);
void app_config_set_in_gain_db(uint8_t gain_db);

void app_config_set_usb_state(usb_link_state_t state, bool spk_streaming, bool mic_streaming);
usb_link_state_t app_config_get_usb_state(bool *spk_streaming, bool *mic_streaming);

void app_config_set_codec_ready(bool ready);
bool app_config_is_codec_ready(void);

void app_config_set_module_ready(bool ready);
bool app_config_is_module_ready(void);

void app_config_set_hp_inserted(bool inserted);
bool app_config_is_hp_inserted(void);

bool app_config_is_valid_uac_version(uint8_t uac_version);
bool app_config_is_valid_rate(uint32_t rate_hz);
bool app_config_is_valid_bits(uint8_t bit_depth);

#ifdef __cplusplus
}
#endif
