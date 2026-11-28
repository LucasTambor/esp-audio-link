#include "app_config.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "app_config";
static const char *NVS_NS = "audio_link";

static SemaphoreHandle_t s_lock = NULL;
static TaskHandle_t s_flush_task = NULL;

static app_audio_state_t s_state = {
    .uac_version = 2,
    .sample_rate_hz = 48000,
    .bit_depth = 24,
    .analog_bypass = false,
    .volume_pct = 80,
    .muted = false,
    .hp_jack = APP_HP_JACK_TRS_OMTP,
    .out_mode = ES8388_OUT_STEREO,
    .in_source = APP_IN_SRC_TRS_LINE,
    .in_ch = ES8388_IN_STEREO,
    .in_gain_db = 0,
};

static usb_link_state_t s_usb_state = USB_LINK_DETACHED;
static bool s_spk_active = false;
static bool s_mic_active = false;
static bool s_codec_ready = false;
static bool s_module_ready = false;
static bool s_hp_inserted = false;

bool app_config_is_valid_uac_version(uint8_t uac_version)
{
    return uac_version == 1 || uac_version == 2;
}

bool app_config_is_valid_rate(uint32_t rate_hz)
{
    return rate_hz == 16000 || rate_hz == 32000 || rate_hz == 44100 || rate_hz == 48000;
}

bool app_config_is_valid_bits(uint8_t bit_depth)
{
    return bit_depth == 16 || bit_depth == 24;
}

static bool is_valid_in_gain(uint8_t gain_db)
{
    return gain_db <= 24U && (gain_db % 6U) == 0U;
}

static void schedule_nvs_save(void)
{
    if (s_flush_task != NULL) {
        xTaskNotifyGive(s_flush_task);
    }
}

static void nvs_flush_worker(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        /* Coalesce rapid slider/button touches over 400 ms before committing flash. */
        while (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(400)) > 0) {
        }

        app_audio_state_t snap;
        app_config_get(&snap);

        nvs_handle_t h = 0;
        if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
            (void)nvs_set_u8(h, "uac_ver", snap.uac_version);
            (void)nvs_set_u32(h, "rate_hz", snap.sample_rate_hz);
            (void)nvs_set_u8(h, "bit_depth", snap.bit_depth);
            (void)nvs_set_u8(h, "bypass", snap.analog_bypass ? 1U : 0U);
            (void)nvs_set_i32(h, "vol_pct", snap.volume_pct);
            (void)nvs_set_u8(h, "hp_jack", (uint8_t)snap.hp_jack);
            (void)nvs_set_u8(h, "out_mode", (uint8_t)snap.out_mode);
            (void)nvs_set_u8(h, "in_src", (uint8_t)snap.in_source);
            (void)nvs_set_u8(h, "in_ch", (uint8_t)snap.in_ch);
            (void)nvs_set_u8(h, "in_gain", snap.in_gain_db);
            (void)nvs_commit(h);
            nvs_close(h);
            ESP_LOGD(TAG, "Saved NVS: UAC %u.0 %luHz/%ub jack=%u out=%u in=%u/%u/+%udB",
                     snap.uac_version, (unsigned long)snap.sample_rate_hz, snap.bit_depth,
                     (unsigned)snap.hp_jack, (unsigned)snap.out_mode,
                     (unsigned)snap.in_source, (unsigned)snap.in_ch, snap.in_gain_db);
        }
    }
}

esp_err_t app_config_init(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    nvs_handle_t h = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        uint8_t u8v = 0;
        uint32_t rate = s_state.sample_rate_hz;
        int32_t vol = s_state.volume_pct;

        if (nvs_get_u8(h, "uac_ver", &u8v) == ESP_OK && app_config_is_valid_uac_version(u8v)) {
            s_state.uac_version = u8v;
        }
        if (nvs_get_u32(h, "rate_hz", &rate) == ESP_OK && app_config_is_valid_rate(rate)) {
            s_state.sample_rate_hz = rate;
        }
        if (nvs_get_u8(h, "bit_depth", &u8v) == ESP_OK && app_config_is_valid_bits(u8v)) {
            s_state.bit_depth = u8v;
        }
        if (nvs_get_u8(h, "bypass", &u8v) == ESP_OK) {
            s_state.analog_bypass = (u8v != 0U);
        }
        if (nvs_get_i32(h, "vol_pct", &vol) == ESP_OK && vol >= 0 && vol <= 100) {
            s_state.volume_pct = (int)vol;
        }
        if (nvs_get_u8(h, "hp_jack", &u8v) == ESP_OK && u8v <= (uint8_t)APP_HP_JACK_CTIA) {
            s_state.hp_jack = (app_hp_jack_t)u8v;
        }
        if (nvs_get_u8(h, "out_mode", &u8v) == ESP_OK && u8v <= (uint8_t)ES8388_OUT_MONO_INVR) {
            s_state.out_mode = (es8388_out_mode_t)u8v;
        }
        if (nvs_get_u8(h, "in_src", &u8v) == ESP_OK && u8v <= (uint8_t)APP_IN_SRC_TRRS_MIC) {
            s_state.in_source = (app_in_source_t)u8v;
        }
        if (nvs_get_u8(h, "in_ch", &u8v) == ESP_OK && u8v <= (uint8_t)ES8388_IN_SWAP_LR) {
            s_state.in_ch = (es8388_in_ch_t)u8v;
        }
        if (nvs_get_u8(h, "in_gain", &u8v) == ESP_OK && is_valid_in_gain(u8v)) {
            s_state.in_gain_db = u8v;
        }
        nvs_close(h);
    }

    if (s_flush_task == NULL) {
        (void)xTaskCreatePinnedToCore(nvs_flush_worker, "nvs_flush", 3072, NULL, 2, &s_flush_task, 1);
    }

    ESP_LOGI(TAG, "Loaded config: UAC %u.0, %lu Hz, %u-bit, jack=%s, out=%u, in=%u/%u/+%udB, vol=%d%%",
             s_state.uac_version, (unsigned long)s_state.sample_rate_hz, s_state.bit_depth,
             s_state.hp_jack == APP_HP_JACK_CTIA ? "CTIA" : "TRS/OMTP",
             (unsigned)s_state.out_mode, (unsigned)s_state.in_source,
             (unsigned)s_state.in_ch, s_state.in_gain_db, s_state.volume_pct);
    return ESP_OK;
}

void app_config_get(app_audio_state_t *out)
{
    if (out == NULL) {
        return;
    }
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    *out = s_state;
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

void app_config_set_protocol(uint8_t uac_version, uint32_t sample_rate_hz, uint8_t bit_depth)
{
    if (!app_config_is_valid_uac_version(uac_version) ||
        !app_config_is_valid_rate(sample_rate_hz) ||
        !app_config_is_valid_bits(bit_depth)) {
        return;
    }
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.uac_version != uac_version ||
        s_state.sample_rate_hz != sample_rate_hz ||
        s_state.bit_depth != bit_depth) {
        s_state.uac_version = uac_version;
        s_state.sample_rate_hz = sample_rate_hz;
        s_state.bit_depth = bit_depth;
        changed = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        schedule_nvs_save();
    }
}

void app_config_set_bypass(bool enabled)
{
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.analog_bypass != enabled) {
        s_state.analog_bypass = enabled;
        changed = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        schedule_nvs_save();
    }
}

void app_config_set_volume(int volume_pct)
{
    if (volume_pct < 0) {
        volume_pct = 0;
    } else if (volume_pct > 100) {
        volume_pct = 100;
    }
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.volume_pct != volume_pct) {
        s_state.volume_pct = volume_pct;
        changed = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        schedule_nvs_save();
    }
}

void app_config_set_mute(bool muted)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state.muted = muted;
    xSemaphoreGive(s_lock);
}

void app_config_set_hp_jack(app_hp_jack_t jack)
{
    if ((int)jack < (int)APP_HP_JACK_TRS_OMTP || (int)jack > (int)APP_HP_JACK_CTIA) {
        return;
    }
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.hp_jack != jack) {
        s_state.hp_jack = jack;
        changed = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        schedule_nvs_save();
    }
}

void app_config_set_out_mode(es8388_out_mode_t mode)
{
    if ((int)mode < (int)ES8388_OUT_STEREO || (int)mode > (int)ES8388_OUT_MONO_INVR) {
        return;
    }
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.out_mode != mode) {
        s_state.out_mode = mode;
        changed = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        schedule_nvs_save();
    }
}

void app_config_set_in_source(app_in_source_t src)
{
    if ((int)src < (int)APP_IN_SRC_TRS_LINE || (int)src > (int)APP_IN_SRC_TRRS_MIC) {
        return;
    }
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.in_source != src) {
        s_state.in_source = src;
        changed = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        schedule_nvs_save();
    }
}

void app_config_set_in_channel(es8388_in_ch_t ch)
{
    if ((int)ch < (int)ES8388_IN_STEREO || (int)ch > (int)ES8388_IN_SWAP_LR) {
        return;
    }
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.in_ch != ch) {
        s_state.in_ch = ch;
        changed = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        schedule_nvs_save();
    }
}

void app_config_set_in_gain_db(uint8_t gain_db)
{
    if (!is_valid_in_gain(gain_db)) {
        return;
    }
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.in_gain_db != gain_db) {
        s_state.in_gain_db = gain_db;
        changed = true;
    }
    xSemaphoreGive(s_lock);
    if (changed) {
        schedule_nvs_save();
    }
}

void app_config_set_usb_state(usb_link_state_t state, bool spk_streaming, bool mic_streaming)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_usb_state = state;
    s_spk_active = spk_streaming;
    s_mic_active = mic_streaming;
    xSemaphoreGive(s_lock);
}

usb_link_state_t app_config_get_usb_state(bool *spk_streaming, bool *mic_streaming)
{
    usb_link_state_t state;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    state = s_usb_state;
    if (spk_streaming != NULL) {
        *spk_streaming = s_spk_active;
    }
    if (mic_streaming != NULL) {
        *mic_streaming = s_mic_active;
    }
    xSemaphoreGive(s_lock);
    return state;
}

void app_config_set_codec_ready(bool ready)
{
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    s_codec_ready = ready;
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

bool app_config_is_codec_ready(void)
{
    bool ready;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    ready = s_codec_ready;
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
    return ready;
}

void app_config_set_module_ready(bool ready)
{
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    s_module_ready = ready;
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

bool app_config_is_module_ready(void)
{
    bool ready;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    ready = s_module_ready;
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
    return ready;
}

void app_config_set_hp_inserted(bool inserted)
{
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    s_hp_inserted = inserted;
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

bool app_config_is_hp_inserted(void)
{
    bool ins;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    ins = s_hp_inserted;
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
    return ins;
}
