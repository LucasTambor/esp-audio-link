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
    .sample_rate_hz = 48000,
    .bit_depth = 16,
    .analog_bypass = false,
    .volume_pct = 80,
    .muted = false,
};

static usb_link_state_t s_usb_state = USB_LINK_DETACHED;
static bool s_spk_active = false;
static bool s_mic_active = false;
static bool s_codec_ready = false;

bool app_config_is_valid_rate(uint32_t rate_hz)
{
    return rate_hz == 16000 || rate_hz == 32000 || rate_hz == 44100 || rate_hz == 48000;
}

bool app_config_is_valid_bits(uint8_t bit_depth)
{
    return bit_depth == 16 || bit_depth == 24;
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
            (void)nvs_set_u32(h, "rate_hz", snap.sample_rate_hz);
            (void)nvs_set_u8(h, "bit_depth", snap.bit_depth);
            (void)nvs_set_u8(h, "bypass", snap.analog_bypass ? 1U : 0U);
            (void)nvs_set_i32(h, "vol_pct", snap.volume_pct);
            (void)nvs_commit(h);
            nvs_close(h);
            ESP_LOGD(TAG, "Saved NVS: %lu Hz, %u-bit, bypass=%d, vol=%d%%",
                     (unsigned long)snap.sample_rate_hz, snap.bit_depth,
                     (int)snap.analog_bypass, snap.volume_pct);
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
        uint32_t rate = s_state.sample_rate_hz;
        uint8_t bits = s_state.bit_depth;
        uint8_t bypass = 0;
        int32_t vol = s_state.volume_pct;

        if (nvs_get_u32(h, "rate_hz", &rate) == ESP_OK && app_config_is_valid_rate(rate)) {
            s_state.sample_rate_hz = rate;
        }
        if (nvs_get_u8(h, "bit_depth", &bits) == ESP_OK && app_config_is_valid_bits(bits)) {
            s_state.bit_depth = bits;
        }
        if (nvs_get_u8(h, "bypass", &bypass) == ESP_OK) {
            s_state.analog_bypass = (bypass != 0U);
        }
        if (nvs_get_i32(h, "vol_pct", &vol) == ESP_OK && vol >= 0 && vol <= 100) {
            s_state.volume_pct = (int)vol;
        }
        nvs_close(h);
    }

    if (s_flush_task == NULL) {
        (void)xTaskCreatePinnedToCore(nvs_flush_worker, "nvs_flush", 3072, NULL, 2, &s_flush_task, 1);
    }

    ESP_LOGI(TAG, "Loaded config: %lu Hz, %u-bit, bypass=%s, vol=%d%%",
             (unsigned long)s_state.sample_rate_hz, s_state.bit_depth,
             s_state.analog_bypass ? "ON" : "OFF", s_state.volume_pct);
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

void app_config_set_protocol(uint32_t sample_rate_hz, uint8_t bit_depth)
{
    if (!app_config_is_valid_rate(sample_rate_hz) || !app_config_is_valid_bits(bit_depth)) {
        return;
    }
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_state.sample_rate_hz != sample_rate_hz || s_state.bit_depth != bit_depth) {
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
