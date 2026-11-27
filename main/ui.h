#pragma once

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Build the 320x240 UAC 1.0 Audio Link touchscreen UI inside esp_lv_adapter_lock(). */
void ui_init(lv_display_t *disp);

#ifdef __cplusplus
}
#endif
