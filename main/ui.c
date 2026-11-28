#include "ui.h"

#include <stdatomic.h>
#include <stdio.h>

#include "app_config.h"
#include "board_init.h"
#include "es8388_audio.h"
#include "esp_lv_adapter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "uac1_device.h"

static const uint32_t s_rates[4] = {16000, 32000, 44100, 48000};
static const char *const s_rate_labels[4] = {"16 kHz", "32 kHz", "44.1 kHz", "48 kHz"};

static const uint8_t s_bits[2] = {16, 24};
static const char *const s_bit_labels[2] = {"16-bit", "24-bit"};

static const char *const s_hp_jack_labels[2] = {"TRS / OMTP", "CTIA 4-POLE"};
static const char *const s_out_mode_labels[4] = {"STEREO", "MONO", "SWAP", "INV-R"};
static const char *const s_in_src_labels[3] = {"TRS LINE", "TRS MIC", "TRRS MIC"};
static const char *const s_in_ch_labels[4] = {"STEREO", "TIP-L", "RING-R", "SWAP"};
static const uint8_t s_in_gains[5] = {0, 6, 12, 18, 24};
static const char *const s_in_gain_labels[5] = {"0dB", "+6dB", "+12dB", "+18dB", "+24dB"};

static uint8_t s_active_page = 0; /* 0 = USB & Protocol, 1 = I/O & Jack Config */

static uint8_t s_staged_uac_ver = 2;
static uint32_t s_staged_rate_hz = 48000;
static uint8_t s_staged_bits = 24;

static uint8_t s_last_active_uac_ver = 2;
static uint32_t s_last_active_rate_hz = 48000;
static uint8_t s_last_active_bits = 24;

static atomic_bool s_apply_busy = false;
static atomic_uint_fast8_t s_req_uac_ver = 2;
static atomic_uint_fast32_t s_req_rate_hz = 48000;
static atomic_uint_fast8_t s_req_bits = 24;
static TaskHandle_t s_apply_worker = NULL;

static atomic_bool s_io_dirty = false;
static atomic_bool s_vol_dirty = false;
static atomic_bool s_bypass_dirty = false;
static TaskHandle_t s_io_worker = NULL;

/* Shared header widgets */
static lv_obj_t *s_nav_btn = NULL;
static lv_obj_t *s_nav_lbl = NULL;
static lv_obj_t *s_uac_ver_btn = NULL;
static lv_obj_t *s_uac_ver_lbl = NULL;
static lv_obj_t *s_hp_det_pill = NULL;
static lv_obj_t *s_hp_det_lbl = NULL;
static lv_obj_t *s_status_pill = NULL;
static lv_obj_t *s_status_lbl = NULL;

/* Page containers */
static lv_obj_t *s_page_usb = NULL;
static lv_obj_t *s_page_io = NULL;

/* Screen 1 (USB & Protocol) widgets */
static lv_obj_t *s_rate_btns[4] = {0};
static lv_obj_t *s_bit_btns[2] = {0};
static lv_obj_t *s_apply_btn = NULL;
static lv_obj_t *s_apply_lbl = NULL;
static lv_obj_t *s_bypass_lbl = NULL;
static lv_obj_t *s_bypass_sw = NULL;
static lv_obj_t *s_vol_btn = NULL;
static lv_obj_t *s_vol_lbl = NULL;
static lv_obj_t *s_vol_slider = NULL;

/* Screen 2 (I/O & Jack Config) widgets */
static lv_obj_t *s_hp_jack_btns[2] = {0};
static lv_obj_t *s_out_mode_btns[4] = {0};
static lv_obj_t *s_in_src_btns[3] = {0};
static lv_obj_t *s_in_ch_btns[4] = {0};
static lv_obj_t *s_in_gain_btns[5] = {0};

static void apply_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const uint8_t uac_ver = (uint8_t)atomic_load(&s_req_uac_ver);
        const uint32_t rate = (uint32_t)atomic_load(&s_req_rate_hz);
        const uint8_t bits = (uint8_t)atomic_load(&s_req_bits);
        atomic_store(&s_apply_busy, true);
        (void)uac1_device_apply_protocol(uac_ver, rate, bits);
        atomic_store(&s_apply_busy, false);
    }
}

static void io_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        /* Wake immediately on UI I/O edits or every 400 ms to poll J2 headphone insertion. */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(400));

        app_audio_state_t st;
        app_config_get(&st);

        if (atomic_exchange(&s_io_dirty, false)) {
            board_apply_io_config(&st);
        }
        if (atomic_exchange(&s_bypass_dirty, false) && app_config_is_codec_ready()) {
            (void)es8388_audio_set_analog_bypass(st.analog_bypass);
        }
        if (atomic_exchange(&s_vol_dirty, false) && app_config_is_codec_ready()) {
            (void)es8388_audio_set_mute(st.muted);
            (void)es8388_audio_set_volume(st.volume_pct);
        }

        board_poll_hp_inserted();
    }
}

static void notify_io_worker(void)
{
    if (s_io_worker != NULL) {
        xTaskNotifyGive(s_io_worker);
    }
}

static void refresh_page_visibility(void)
{
    const bool on_io = (s_active_page == 1U);
    lv_obj_set_hidden(s_page_usb, on_io);
    lv_obj_set_hidden(s_page_io, !on_io);
    lv_obj_set_hidden(s_uac_ver_btn, on_io);
    lv_obj_set_hidden(s_hp_det_pill, !on_io);
    lv_label_set_text(s_nav_lbl, on_io ? "< USB LINK" : "I/O JACK >");
}

static void refresh_protocol_buttons(const app_audio_state_t *active)
{
    const bool busy = atomic_load(&s_apply_busy);
    const bool ver_dirty = (s_staged_uac_ver != active->uac_version);
    const bool dirty = ver_dirty ||
                       (s_staged_rate_hz != active->sample_rate_hz) ||
                       (s_staged_bits != active->bit_depth);

    if (s_uac_ver_btn != NULL && s_uac_ver_lbl != NULL) {
        lv_label_set_text(s_uac_ver_lbl, (s_staged_uac_ver == 2U) ? "UAC 2.0" : "UAC 1.0");
        lv_obj_set_style_bg_color(s_uac_ver_btn,
                                  lv_color_hex(ver_dirty ? 0xD97706 : 0x2563EB), LV_PART_MAIN);
    }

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

static void refresh_io_buttons(const app_audio_state_t *st)
{
    for (int i = 0; i < 2; ++i) {
        const bool sel = ((int)st->hp_jack == i);
        lv_obj_set_style_bg_color(s_hp_jack_btns[i],
                                  lv_color_hex(sel ? 0x2563EB : 0x1E2633), LV_PART_MAIN);
    }
    for (int i = 0; i < 4; ++i) {
        const bool sel = ((int)st->out_mode == i);
        lv_obj_set_style_bg_color(s_out_mode_btns[i],
                                  lv_color_hex(sel ? 0x2563EB : 0x1E2633), LV_PART_MAIN);
    }
    for (int i = 0; i < 3; ++i) {
        const bool sel = ((int)st->in_source == i);
        const uint32_t active_col = (i == (int)APP_IN_SRC_TRS_MIC) ? 0xD97706 : 0x2563EB;
        lv_obj_set_style_bg_color(s_in_src_btns[i],
                                  lv_color_hex(sel ? active_col : 0x1E2633), LV_PART_MAIN);
    }
    for (int i = 0; i < 4; ++i) {
        const bool sel = ((int)st->in_ch == i);
        lv_obj_set_style_bg_color(s_in_ch_btns[i],
                                  lv_color_hex(sel ? 0x2563EB : 0x1E2633), LV_PART_MAIN);
    }
    for (int i = 0; i < 5; ++i) {
        const bool sel = (st->in_gain_db == s_in_gains[i]);
        lv_obj_set_style_bg_color(s_in_gain_btns[i],
                                  lv_color_hex(sel ? 0x2563EB : 0x1E2633), LV_PART_MAIN);
    }
}

static void on_nav_clicked(lv_event_t *e)
{
    (void)e;
    s_active_page = (s_active_page == 0U) ? 1U : 0U;
    refresh_page_visibility();
}

static void on_screen_gesture(lv_event_t *e)
{
    (void)e;
    lv_indev_t *indev = lv_indev_active();
    if (indev == NULL) {
        return;
    }
    const lv_dir_t dir = lv_indev_get_gesture_dir(indev);
    if (dir == LV_DIR_LEFT && s_active_page == 0U) {
        s_active_page = 1U;
        refresh_page_visibility();
    } else if (dir == LV_DIR_RIGHT && s_active_page == 1U) {
        s_active_page = 0U;
        refresh_page_visibility();
    }
}

static void on_uac_ver_clicked(lv_event_t *e)
{
    (void)e;
    if (!atomic_load(&s_apply_busy)) {
        s_staged_uac_ver = (s_staged_uac_ver == 2U) ? 1U : 2U;
        app_audio_state_t st;
        app_config_get(&st);
        refresh_protocol_buttons(&st);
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
    atomic_store(&s_req_uac_ver, s_staged_uac_ver);
    atomic_store(&s_req_rate_hz, s_staged_rate_hz);
    atomic_store(&s_req_bits, s_staged_bits);
    xTaskNotifyGive(s_apply_worker);
}

static void on_bypass_changed(lv_event_t *e)
{
    lv_obj_t *sw = lv_event_get_target_obj(e);
    const bool en = lv_obj_has_state(sw, LV_STATE_CHECKED);
    app_config_set_bypass(en);
    atomic_store(&s_bypass_dirty, true);
    notify_io_worker();
    lv_obj_set_style_text_color(s_bypass_lbl,
                                lv_color_hex(en ? 0xFBBF24 : 0xE6EDF3), LV_PART_MAIN);
}

static void on_vol_slider_changed(lv_event_t *e)
{
    lv_obj_t *slider = lv_event_get_target_obj(e);
    const int pct = (int)lv_slider_get_value(slider);
    app_config_set_mute(false);
    app_config_set_volume(pct);
    uac1_device_sync_mute_from_ui(false);
    uac1_device_sync_volume_from_ui(pct);
    atomic_store(&s_vol_dirty, true);
    notify_io_worker();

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
    app_config_set_mute(next_mute);
    uac1_device_sync_mute_from_ui(next_mute);
    atomic_store(&s_vol_dirty, true);
    notify_io_worker();
}

static void on_hp_jack_clicked(lv_event_t *e)
{
    const uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);
    if (idx < 2) {
        app_config_set_hp_jack((app_hp_jack_t)idx);
        app_audio_state_t st;
        app_config_get(&st);
        refresh_io_buttons(&st);
        atomic_store(&s_io_dirty, true);
        notify_io_worker();
    }
}

static void on_out_mode_clicked(lv_event_t *e)
{
    const uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);
    if (idx < 4) {
        app_config_set_out_mode((es8388_out_mode_t)idx);
        app_audio_state_t st;
        app_config_get(&st);
        refresh_io_buttons(&st);
        atomic_store(&s_io_dirty, true);
        notify_io_worker();
    }
}

static void on_in_src_clicked(lv_event_t *e)
{
    const uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);
    if (idx < 3) {
        app_config_set_in_source((app_in_source_t)idx);
        /* TRRS headset mic is single-channel on LIN1; auto-select TIP-L mono routing for convenience. */
        if ((app_in_source_t)idx == APP_IN_SRC_TRRS_MIC) {
            app_config_set_in_channel(ES8388_IN_MONO_L);
        }
        app_audio_state_t st;
        app_config_get(&st);
        refresh_io_buttons(&st);
        atomic_store(&s_io_dirty, true);
        notify_io_worker();
    }
}

static void on_in_ch_clicked(lv_event_t *e)
{
    const uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);
    if (idx < 4) {
        app_config_set_in_channel((es8388_in_ch_t)idx);
        app_audio_state_t st;
        app_config_get(&st);
        refresh_io_buttons(&st);
        atomic_store(&s_io_dirty, true);
        notify_io_worker();
    }
}

static void on_in_gain_clicked(lv_event_t *e)
{
    const uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);
    if (idx < 5) {
        app_config_set_in_gain_db(s_in_gains[idx]);
        app_audio_state_t st;
        app_config_get(&st);
        refresh_io_buttons(&st);
        atomic_store(&s_io_dirty, true);
        notify_io_worker();
    }
}

static void ui_sync_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    app_audio_state_t st;
    app_config_get(&st);

    /* Track host-driven UAC 2.0 Clock Source / Alt-setting changes onto non-dirty UI buttons. */
    if (!atomic_load(&s_apply_busy)) {
        const bool was_dirty = (s_staged_uac_ver != s_last_active_uac_ver) ||
                               (s_staged_rate_hz != s_last_active_rate_hz) ||
                               (s_staged_bits != s_last_active_bits);
        if (st.uac_version != s_last_active_uac_ver ||
            st.sample_rate_hz != s_last_active_rate_hz ||
            st.bit_depth != s_last_active_bits) {
            if (!was_dirty) {
                s_staged_uac_ver = st.uac_version;
                s_staged_rate_hz = st.sample_rate_hz;
                s_staged_bits = st.bit_depth;
            }
            s_last_active_uac_ver = st.uac_version;
            s_last_active_rate_hz = st.sample_rate_hz;
            s_last_active_bits = st.bit_depth;
        }
    }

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

    const bool hp_in = app_config_is_hp_inserted();
    lv_obj_set_style_bg_color(s_hp_det_pill,
                              lv_color_hex(hp_in ? 0x15803D : 0x374151), LV_PART_MAIN);
    lv_label_set_text(s_hp_det_lbl, hp_in ? "J2: PLUG IN" : "J2: NO PLUG");

    refresh_protocol_buttons(&st);
    refresh_io_buttons(&st);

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

static lv_obj_t *make_panel(lv_obj_t *parent, int x, int y, int w, int h, bool card_style)
{
    lv_obj_t *obj = lv_obj_create(parent);
    lv_obj_set_scrollable(obj, false);
    lv_obj_set_pos(obj, x, y);
    lv_obj_set_size(obj, w, h);
    lv_obj_set_style_pad_all(obj, 0, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(obj, 0, LV_PART_MAIN);
    if (card_style) {
        lv_obj_set_style_radius(obj, 7, LV_PART_MAIN);
        lv_obj_set_style_bg_color(obj, lv_color_hex(0x161B22), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, LV_PART_MAIN);
        lv_obj_set_style_border_width(obj, 1, LV_PART_MAIN);
        lv_obj_set_style_border_color(obj, lv_color_hex(0x30363D), LV_PART_MAIN);
    } else {
        lv_obj_set_style_radius(obj, 0, LV_PART_MAIN);
        lv_obj_set_style_bg_opa(obj, LV_OPA_TRANSP, LV_PART_MAIN);
        lv_obj_set_style_border_width(obj, 0, LV_PART_MAIN);
    }
    return obj;
}

static lv_obj_t *make_tag(lv_obj_t *parent, int x, int y, const char *txt)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, txt);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(lbl, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_pos(lbl, x, y);
    return lbl;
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
    s_staged_uac_ver = init_st.uac_version;
    s_staged_rate_hz = init_st.sample_rate_hz;
    s_staged_bits = init_st.bit_depth;
    s_last_active_uac_ver = init_st.uac_version;
    s_last_active_rate_hz = init_st.sample_rate_hz;
    s_last_active_bits = init_st.bit_depth;

    if (s_apply_worker == NULL) {
        (void)xTaskCreatePinnedToCore(apply_worker_task, "uac_apply", 4096, NULL,
                                      4, &s_apply_worker, 1);
    }
    if (s_io_worker == NULL) {
        (void)xTaskCreatePinnedToCore(io_worker_task, "io_cfg", 3072, NULL,
                                      4, &s_io_worker, 1);
    }

    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return;
    }

    lv_obj_t *scr = lv_display_get_screen_active(disp);
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0D1117), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_pad_all(scr, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(scr, on_screen_gesture, LV_EVENT_GESTURE, NULL);

    /*------------------------------------------------------------------
     * Shared Top Header Bar (y = 4..30)
     *------------------------------------------------------------------*/
    s_nav_btn = make_button(scr, 6, 4, 96, 25, "I/O JACK >", on_nav_clicked, NULL);
    lv_obj_set_style_bg_color(s_nav_btn, lv_color_hex(0x0F766E), LV_PART_MAIN);
    lv_obj_set_style_border_color(s_nav_btn, lv_color_hex(0x14B8A6), LV_PART_MAIN);
    s_nav_lbl = lv_obj_get_child(s_nav_btn, 0);

    s_uac_ver_btn = make_button(scr, 108, 4, 102, 25,
                                (init_st.uac_version == 2U) ? "UAC 2.0" : "UAC 1.0",
                                on_uac_ver_clicked, NULL);
    s_uac_ver_lbl = lv_obj_get_child(s_uac_ver_btn, 0);

    s_hp_det_pill = lv_obj_create(scr);
    lv_obj_set_scrollable(s_hp_det_pill, false);
    lv_obj_set_pos(s_hp_det_pill, 108, 4);
    lv_obj_set_size(s_hp_det_pill, 102, 25);
    lv_obj_set_style_radius(s_hp_det_pill, 12, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_hp_det_pill, lv_color_hex(0x374151), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_hp_det_pill, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_hp_det_pill, 0, LV_PART_MAIN);
    s_hp_det_lbl = lv_label_create(s_hp_det_pill);
    lv_label_set_text(s_hp_det_lbl, "J2: NO PLUG");
    lv_obj_set_style_text_font(s_hp_det_lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_hp_det_lbl, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_center(s_hp_det_lbl);

    s_status_pill = lv_obj_create(scr);
    lv_obj_set_scrollable(s_status_pill, false);
    lv_obj_set_pos(s_status_pill, 216, 4);
    lv_obj_set_size(s_status_pill, 98, 25);
    lv_obj_set_style_radius(s_status_pill, 12, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(0x374151), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_status_pill, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_status_pill, 0, LV_PART_MAIN);
    s_status_lbl = lv_label_create(s_status_pill);
    lv_label_set_text(s_status_lbl, "NO HOST");
    lv_obj_set_style_text_font(s_status_lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_status_lbl, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_center(s_status_lbl);

    /*------------------------------------------------------------------
     * Screen 1: USB & Protocol Configuration (y = 33..239)
     *------------------------------------------------------------------*/
    s_page_usb = make_panel(scr, 0, 33, 320, 207, false);

    (void)make_tag(s_page_usb, 8, 3, "SAMPLE RATE");
    for (int i = 0; i < 4; ++i) {
        s_rate_btns[i] = make_button(s_page_usb, 8 + i * 77, 20, 73, 34,
                                     s_rate_labels[i], on_rate_btn_clicked, (void *)(uintptr_t)i);
    }

    (void)make_tag(s_page_usb, 8, 61, "BIT DEPTH");
    for (int i = 0; i < 2; ++i) {
        s_bit_btns[i] = make_button(s_page_usb, 8 + i * 98, 78, 94, 34,
                                    s_bit_labels[i], on_bit_btn_clicked, (void *)(uintptr_t)i);
    }

    s_apply_btn = make_button(s_page_usb, 208, 69, 104, 43, "ACTIVE", on_apply_clicked, NULL);
    s_apply_lbl = lv_obj_get_child(s_apply_btn, 0);
    lv_obj_set_style_text_font(s_apply_lbl, &lv_font_montserrat_14, LV_PART_MAIN);

    lv_obj_t *mon_card = make_panel(s_page_usb, 8, 121, 304, 80, true);

    s_bypass_lbl = lv_label_create(mon_card);
    lv_label_set_text(s_bypass_lbl, "CODEC BYPASS (MONITOR)");
    lv_obj_set_style_text_font(s_bypass_lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_bypass_lbl, lv_color_hex(0xE6EDF3), LV_PART_MAIN);
    lv_obj_set_pos(s_bypass_lbl, 10, 12);

    s_bypass_sw = lv_switch_create(mon_card);
    lv_obj_set_size(s_bypass_sw, 50, 26);
    lv_obj_set_pos(s_bypass_sw, 242, 7);
    lv_obj_set_style_bg_color(s_bypass_sw, lv_color_hex(0xD97706), LV_PART_INDICATOR | LV_STATE_CHECKED);
    if (init_st.analog_bypass) {
        lv_obj_add_state(s_bypass_sw, LV_STATE_CHECKED);
    }
    lv_obj_add_event_cb(s_bypass_sw, on_bypass_changed, LV_EVENT_VALUE_CHANGED, NULL);

    s_vol_btn = make_button(mon_card, 10, 44, 62, 26, "80%", on_mute_clicked, NULL);
    s_vol_lbl = lv_obj_get_child(s_vol_btn, 0);

    s_vol_slider = lv_slider_create(mon_card);
    lv_slider_set_range(s_vol_slider, 0, 100);
    lv_slider_set_value(s_vol_slider, init_st.volume_pct, LV_ANIM_OFF);
    lv_obj_set_pos(s_vol_slider, 84, 51);
    lv_obj_set_size(s_vol_slider, 206, 12);
    lv_obj_set_gesture_bubble(s_vol_slider, false);
    lv_obj_set_style_bg_color(s_vol_slider, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_vol_slider, lv_color_hex(0x2563EB), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_vol_slider, lv_color_hex(0xF0F6FC), LV_PART_KNOB);
    lv_obj_add_event_cb(s_vol_slider, on_vol_slider_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /*------------------------------------------------------------------
     * Screen 2: Input & Output Jack Configuration (y = 33..239)
     *------------------------------------------------------------------*/
    s_page_io = make_panel(scr, 0, 33, 320, 207, false);

    /* Output Jack (J2) Card: Connector Standard (TRS/OMTP vs CTIA) + Routing/Phase */
    lv_obj_t *out_card = make_panel(s_page_io, 6, 2, 308, 82, true);
    (void)make_tag(out_card, 8, 14, "OUT");
    for (int i = 0; i < 2; ++i) {
        s_hp_jack_btns[i] = make_button(out_card, 44 + i * 130, 6, 126, 30,
                                        s_hp_jack_labels[i], on_hp_jack_clicked, (void *)(uintptr_t)i);
    }

    (void)make_tag(out_card, 5, 52, "MODE");
    for (int i = 0; i < 4; ++i) {
        s_out_mode_btns[i] = make_button(out_card, 44 + i * 65, 44, 62, 30,
                                         s_out_mode_labels[i], on_out_mode_clicked, (void *)(uintptr_t)i);
    }

    /* Input Jack (J1 / J2) Card: Connector/Bias + Channel DATSEL + Analog PGA Gain */
    lv_obj_t *in_card = make_panel(s_page_io, 6, 88, 308, 115, true);
    (void)make_tag(in_card, 8, 14, "IN");
    for (int i = 0; i < 3; ++i) {
        s_in_src_btns[i] = make_button(in_card, 44 + i * 87, 6, 84, 30,
                                       s_in_src_labels[i], on_in_src_clicked, (void *)(uintptr_t)i);
    }

    (void)make_tag(in_card, 8, 50, "CH");
    for (int i = 0; i < 4; ++i) {
        s_in_ch_btns[i] = make_button(in_card, 44 + i * 65, 42, 62, 30,
                                      s_in_ch_labels[i], on_in_ch_clicked, (void *)(uintptr_t)i);
    }

    (void)make_tag(in_card, 5, 86, "GAIN");
    for (int i = 0; i < 5; ++i) {
        s_in_gain_btns[i] = make_button(in_card, 44 + i * 52, 78, 49, 30,
                                        s_in_gain_labels[i], on_in_gain_clicked, (void *)(uintptr_t)i);
    }

    s_active_page = 0U;
    refresh_page_visibility();
    refresh_protocol_buttons(&init_st);
    refresh_io_buttons(&init_st);
    (void)lv_timer_create(ui_sync_timer_cb, 100, NULL);

    esp_lv_adapter_unlock();
}
