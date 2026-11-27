#pragma once

#include <stdbool.h>
#include <stdint.h>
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

typedef struct {
    uint32_t sample_rate_hz; /* 16000, 32000, 44100, 48000 */
    uint8_t bit_depth;       /* 16 or 24 */
    bool analog_bypass;      /* ES8388 post-PGA hardware monitor loopback */
    int volume_pct;          /* 0..100 */
    bool muted;              /* Output mute */
} app_audio_state_t;

esp_err_t app_config_init(void);
void app_config_get(app_audio_state_t *out);

void app_config_set_protocol(uint32_t sample_rate_hz, uint8_t bit_depth);
void app_config_set_bypass(bool enabled);
void app_config_set_volume(int volume_pct);
void app_config_set_mute(bool muted);

void app_config_set_usb_state(usb_link_state_t state, bool spk_streaming, bool mic_streaming);
usb_link_state_t app_config_get_usb_state(bool *spk_streaming, bool *mic_streaming);

void app_config_set_codec_ready(bool ready);
bool app_config_is_codec_ready(void);

bool app_config_is_valid_rate(uint32_t rate_hz);
bool app_config_is_valid_bits(uint8_t bit_depth);

#ifdef __cplusplus
}
#endif
