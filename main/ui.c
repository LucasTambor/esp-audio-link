#include "ui.h"

#include <stdatomic.h>
#include <stdio.h>

#include "app_config.h"
#include "es8388_audio.h"
#include "esp_lv_adapter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "uac1_device.h"

static const uint32_t s_rates[4] = {16000, 32000, 44100, 48000};
static const char *const s_rate_labels[4] = {"16 kHz", "32 kHz", "44.1 kHz", "48 kHz"};

static const uint8_t s_bits[2] = {16, 24};
static const char *const s_bit_labels[2] = {"16-bit", "24-bit"};

static uint32_t s_staged_rate_hz = 48000;
static uint8_t s_staged_bits = 16;

static atomic_bool s_apply_busy = false;
static atomic_uint_fast32_t s_req_rate_hz = 48000;
static atomic_uint_fast8_t s_req_bits = 16;
static TaskHandle_t s_apply_worker = NULL;

static lv_obj_t *s_status_pill = NULL;
static lv_obj_t *s_status_lbl = NULL;
static lv_obj_t *s_rate_btns[4] = {0};
static lv_obj_t *s_bit_btns[2] = {0};
static lv_obj_t *s_apply_btn = NULL;
static lv_obj_t *s_apply_lbl = NULL;
static lv_obj_t *s_bypass_lbl = NULL;
static lv_obj_t *s_bypass_sw = NULL;
static lv_obj_t *s_vol_btn = NULL;
static lv_obj_t *s_vol_lbl = NULL;
static lv_obj_t *s_vol_slider = NULL;

static void apply_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const uint32_t rate = (uint32_t)atomic_load(&s_req_rate_hz);
        const uint8_t bits = (uint8_t)atomic_load(&s_req_bits);
        atomic_store(&s_apply_busy, true);
        (void)uac1_device_apply_protocol(rate, bits);
        atomic_store(&s_apply_busy, false);
    }
}

static void refresh_protocol_buttons(const app_audio_state_t *active)
{
    const bool busy = atomic_load(&s_apply_busy);
    const bool dirty = (s_staged_rate_hz != active->sample_rate_hz) ||
                       (s_staged_bits != active->bit_depth);

    for (int i = 0; i < 4; ++i) {
        const bool is_staged = (s_rates[i] == s_staged_rate_hz);
        const bool is_active = (s_rates[i] == active->sample_rate_hz);
        uint32_t bg = 0x1E2633;
        if (is_staged && is_active) {
            bg = 0x2563EB;
        } else if (is_staged) {
            bg = 0xD97706;
        }
        lv_obj_set_style_bg_color(s_rate_btns[i], lv_color_hex(bg), LV_PART_MAIN);
    }

    for (int i = 0; i < 2; ++i) {
        const bool is_staged = (s_bits[i] == s_staged_bits);
        const bool is_active = (s_bits[i] == active->bit_depth);
        uint32_t bg = 0x1E2633;
        if (is_staged && is_active) {
            bg = 0x2563EB;
        } else if (is_staged) {
            bg = 0xD97706;
        }
        lv_obj_set_style_bg_color(s_bit_btns[i], lv_color_hex(bg), LV_PART_MAIN);
    }

    if (busy) {
        lv_obj_add_state(s_apply_btn, LV_STATE_DISABLED);
        lv_obj_set_style_bg_color(s_apply_btn, lv_color_hex(0xB45309), LV_PART_MAIN);
        lv_label_set_text(s_apply_lbl, "BUSY...");
    } else if (dirty) {
        lv_obj_remove_state(s_apply_btn, LV_STATE_DISABLED);
        lv_obj_set_style_bg_color(s_apply_btn, lv_color_hex(0x16A34A), LV_PART_MAIN);
        lv_label_set_text(s_apply_lbl, "APPLY");
    } else {
        lv_obj_add_state(s_apply_btn, LV_STATE_DISABLED);
        lv_obj_set_style_bg_color(s_apply_btn, lv_color_hex(0x1F2937), LV_PART_MAIN);
        lv_label_set_text(s_apply_lbl, "ACTIVE");
    }
}

static void on_rate_btn_clicked(lv_event_t *e)
{
    const uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);
    if (idx < 4 && !atomic_load(&s_apply_busy)) {
        s_staged_rate_hz = s_rates[idx];
        app_audio_state_t st;
        app_config_get(&st);
        refresh_protocol_buttons(&st);
    }
}

static void on_bit_btn_clicked(lv_event_t *e)
{
    const uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);
    if (idx < 2 && !atomic_load(&s_apply_busy)) {
        s_staged_bits = s_bits[idx];
        app_audio_state_t st;
        app_config_get(&st);
        refresh_protocol_buttons(&st);
    }
}

static void on_apply_clicked(lv_event_t *e)
{
    (void)e;
    if (atomic_load(&s_apply_busy) || s_apply_worker == NULL) {
        return;
    }
    atomic_store(&s_req_rate_hz, s_staged_rate_hz);
    atomic_store(&s_req_bits, s_staged_bits);
    xTaskNotifyGive(s_apply_worker);
}

static void on_bypass_changed(lv_event_t *e)
{
    lv_obj_t *sw = lv_event_get_target_obj(e);
    const bool en = lv_obj_has_state(sw, LV_STATE_CHECKED);
    (void)es8388_audio_set_analog_bypass(en);
    app_config_set_bypass(en);
    lv_obj_set_style_text_color(s_bypass_lbl,
                                lv_color_hex(en ? 0xFBBF24 : 0xE6EDF3), LV_PART_MAIN);
}

static void on_vol_slider_changed(lv_event_t *e)
{
    lv_obj_t *slider = lv_event_get_target_obj(e);
    const int pct = (int)lv_slider_get_value(slider);
    (void)es8388_audio_set_mute(false);
    (void)es8388_audio_set_volume(pct);
    app_config_set_mute(false);
    app_config_set_volume(pct);
    uac1_device_sync_mute_from_ui(false);
    uac1_device_sync_volume_from_ui(pct);

    char buf[16];
    snprintf(buf, sizeof(buf), "%d%%", pct);
    lv_label_set_text(s_vol_lbl, buf);
}

static void on_mute_clicked(lv_event_t *e)
{
    (void)e;
    app_audio_state_t st;
    app_config_get(&st);
    const bool next_mute = !st.muted;
    (void)es8388_audio_set_mute(next_mute);
    app_config_set_mute(next_mute);
    uac1_device_sync_mute_from_ui(next_mute);
}

static void ui_sync_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    app_audio_state_t st;
    app_config_get(&st);

    bool spk = false;
    bool mic = false;
    const usb_link_state_t usb = app_config_get_usb_state(&spk, &mic);
    const bool codec_ok = app_config_is_codec_ready();

    if (!codec_ok) {
        lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(0xDC2626), LV_PART_MAIN);
        lv_label_set_text(s_status_lbl, "M144 OFFLINE");
    } else if (usb == USB_LINK_STREAMING) {
        lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(0x16A34A), LV_PART_MAIN);
        if (spk && mic) {
            lv_label_set_text(s_status_lbl, "DUPLEX");
        } else if (spk) {
            lv_label_set_text(s_status_lbl, "PLAYBACK");
        } else {
            lv_label_set_text(s_status_lbl, "CAPTURE");
        }
    } else if (usb == USB_LINK_MOUNTED) {
        lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(0x0284C7), LV_PART_MAIN);
        lv_label_set_text(s_status_lbl, "USB READY");
    } else if (usb == USB_LINK_SUSPENDED) {
        lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(0x6B7280), LV_PART_MAIN);
        lv_label_set_text(s_status_lbl, "SUSPEND");
    } else {
        lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(0x374151), LV_PART_MAIN);
        lv_label_set_text(s_status_lbl, "NO HOST");
    }

    refresh_protocol_buttons(&st);

    if (st.analog_bypass != lv_obj_has_state(s_bypass_sw, LV_STATE_CHECKED)) {
        if (st.analog_bypass) {
            lv_obj_add_state(s_bypass_sw, LV_STATE_CHECKED);
        } else {
            lv_obj_remove_state(s_bypass_sw, LV_STATE_CHECKED);
        }
    }
    lv_obj_set_style_text_color(s_bypass_lbl,
                                lv_color_hex(st.analog_bypass ? 0xFBBF24 : 0xE6EDF3),
                                LV_PART_MAIN);

    if (!lv_obj_has_state(s_vol_slider, LV_STATE_PRESSED)) {
        if ((int)lv_slider_get_value(s_vol_slider) != st.volume_pct) {
            lv_slider_set_value(s_vol_slider, st.volume_pct, LV_ANIM_OFF);
        }
        if (st.muted) {
            lv_label_set_text(s_vol_lbl, "MUTE");
            lv_obj_set_style_bg_color(s_vol_btn, lv_color_hex(0xDC2626), LV_PART_MAIN);
        } else {
            char buf[16];
            snprintf(buf, sizeof(buf), "%d%%", st.volume_pct);
            lv_label_set_text(s_vol_lbl, buf);
            lv_obj_set_style_bg_color(s_vol_btn, lv_color_hex(0x1E2633), LV_PART_MAIN);
        }
    }
}

static lv_obj_t *make_button(lv_obj_t *parent, int x, int y, int w, int h,
                             const char *txt, lv_event_cb_t cb, void *user_data)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_style_radius(btn, 6, LV_PART_MAIN);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x1E2633), LV_PART_MAIN);
    lv_obj_set_style_border_width(btn, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(btn, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_pad_all(btn, 0, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(btn, 0, LV_PART_MAIN);
    if (cb != NULL) {
        lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
    }

    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, txt);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(lbl, lv_color_hex(0xF0F6FC), LV_PART_MAIN);
    lv_obj_center(lbl);
    return btn;
}

void ui_init(lv_display_t *disp)
{
    if (disp == NULL) {
        return;
    }

    app_audio_state_t init_st;
    app_config_get(&init_st);
    s_staged_rate_hz = init_st.sample_rate_hz;
    s_staged_bits = init_st.bit_depth;

    if (s_apply_worker == NULL) {
        (void)xTaskCreatePinnedToCore(apply_worker_task, "uac_apply", 4096, NULL,
                                      4, &s_apply_worker, 1);
    }

    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return;
    }

    lv_obj_t *scr = lv_display_get_screen_active(disp);
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0D1117), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_pad_all(scr, 0, LV_PART_MAIN);

    /* 1. Header Bar (y = 4..32) */
    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "ESP AUDIO LINK  UAC 1.0");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(title, lv_color_hex(0xE6EDF3), LV_PART_MAIN);
    lv_obj_set_pos(title, 8, 9);

    s_status_pill = lv_obj_create(scr);
    lv_obj_set_scrollable(s_status_pill, false);
    lv_obj_set_pos(s_status_pill, 214, 5);
    lv_obj_set_size(s_status_pill, 98, 24);
    lv_obj_set_style_radius(s_status_pill, 12, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(0x374151), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_status_pill, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_status_pill, 0, LV_PART_MAIN);

    s_status_lbl = lv_label_create(s_status_pill);
    lv_label_set_text(s_status_lbl, "NO HOST");
    lv_obj_set_style_text_font(s_status_lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_status_lbl, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_center(s_status_lbl);

    /* 2. Sample Rate Section (y = 36..90) */
    lv_obj_t *rate_hdr = lv_label_create(scr);
    lv_label_set_text(rate_hdr, "SAMPLE RATE");
    lv_obj_set_style_text_font(rate_hdr, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(rate_hdr, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_pos(rate_hdr, 8, 36);

    for (int i = 0; i < 4; ++i) {
        s_rate_btns[i] = make_button(scr, 8 + i * 77, 53, 73, 34,
                                     s_rate_labels[i], on_rate_btn_clicked, (void *)(uintptr_t)i);
    }

    /* 3. Bit Depth + Apply Section (y = 94..148) */
    lv_obj_t *bit_hdr = lv_label_create(scr);
    lv_label_set_text(bit_hdr, "BIT DEPTH");
    lv_obj_set_style_text_font(bit_hdr, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(bit_hdr, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_pos(bit_hdr, 8, 94);

    for (int i = 0; i < 2; ++i) {
        s_bit_btns[i] = make_button(scr, 8 + i * 98, 111, 94, 34,
                                    s_bit_labels[i], on_bit_btn_clicked, (void *)(uintptr_t)i);
    }

    s_apply_btn = make_button(scr, 208, 102, 104, 43, "ACTIVE", on_apply_clicked, NULL);
    s_apply_lbl = lv_obj_get_child(s_apply_btn, 0);
    lv_obj_set_style_text_font(s_apply_lbl, &lv_font_montserrat_14, LV_PART_MAIN);

    /* 4. Analog Bypass + Volume Card (y = 154..234) */
    lv_obj_t *card = lv_obj_create(scr);
    lv_obj_set_scrollable(card, false);
    lv_obj_set_pos(card, 8, 154);
    lv_obj_set_size(card, 304, 80);
    lv_obj_set_style_radius(card, 8, LV_PART_MAIN);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x161B22), LV_PART_MAIN);
    lv_obj_set_style_border_width(card, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(card, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_pad_all(card, 0, LV_PART_MAIN);

    s_bypass_lbl = lv_label_create(card);
    lv_label_set_text(s_bypass_lbl, "CODEC BYPASS (MONITOR)");
    lv_obj_set_style_text_font(s_bypass_lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_bypass_lbl, lv_color_hex(0xE6EDF3), LV_PART_MAIN);
    lv_obj_set_pos(s_bypass_lbl, 10, 12);

    s_bypass_sw = lv_switch_create(card);
    lv_obj_set_size(s_bypass_sw, 50, 26);
    lv_obj_set_pos(s_bypass_sw, 242, 7);
    lv_obj_set_style_bg_color(s_bypass_sw, lv_color_hex(0xD97706), LV_PART_INDICATOR | LV_STATE_CHECKED);
    if (init_st.analog_bypass) {
        lv_obj_add_state(s_bypass_sw, LV_STATE_CHECKED);
    }
    lv_obj_add_event_cb(s_bypass_sw, on_bypass_changed, LV_EVENT_VALUE_CHANGED, NULL);

    s_vol_btn = make_button(card, 10, 44, 62, 26, "80%", on_mute_clicked, NULL);
    s_vol_lbl = lv_obj_get_child(s_vol_btn, 0);

    s_vol_slider = lv_slider_create(card);
    lv_slider_set_range(s_vol_slider, 0, 100);
    lv_slider_set_value(s_vol_slider, init_st.volume_pct, LV_ANIM_OFF);
    lv_obj_set_pos(s_vol_slider, 84, 51);
    lv_obj_set_size(s_vol_slider, 206, 12);
    lv_obj_set_style_bg_color(s_vol_slider, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_vol_slider, lv_color_hex(0x2563EB), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_vol_slider, lv_color_hex(0xF0F6FC), LV_PART_KNOB);
    lv_obj_add_event_cb(s_vol_slider, on_vol_slider_changed, LV_EVENT_VALUE_CHANGED, NULL);

    refresh_protocol_buttons(&init_st);
    (void)lv_timer_create(ui_sync_timer_cb, 100, NULL);

    esp_lv_adapter_unlock();
}
