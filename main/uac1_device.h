#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize internal USB_OTG Full-Speed PHY, TinyUSB UAC 1.0 / 2.0 descriptors, and Core 0 streaming tasks. */
esp_err_t uac1_device_init(uint8_t uac_version, uint32_t sample_rate_hz, uint8_t bit_depth, int initial_volume_pct);

/* Soft-detach USB, reconfigure ES8388 + I2S0 + UAC 1.0 / 2.0 descriptors, and re-enumerate on USB bus. */
esp_err_t uac1_device_apply_protocol(uint8_t uac_version, uint32_t sample_rate_hz, uint8_t bit_depth);

/* Keep UAC 1.0 / 2.0 Feature Unit volume/mute registers synchronized when changed on local touchscreen UI. */
void uac1_device_sync_volume_from_ui(int volume_pct);
void uac1_device_sync_mute_from_ui(bool muted);

#ifdef __cplusplus
}
#endif
