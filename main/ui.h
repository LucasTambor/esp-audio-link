#pragma once

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Build the two-screen 320x240 Audio Link touchscreen UI (USB Protocol + I/O Jack Config). */
void ui_init(lv_display_t *disp);

#ifdef __cplusplus
}
#endif
