#include "app_config.h"
#include "board_init.h"
#include "esp_err.h"
#include "esp_log.h"
#include "uac1_device.h"
#include "ui.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_ERROR_CHECK(app_config_init());

    app_audio_state_t cfg;
    app_config_get(&cfg);

    ESP_ERROR_CHECK(board_init_i2c_and_rails());

    lv_display_t *disp = board_init_display();
    ui_init(disp);

    /* In UAC 2.0 mode, open ES8388 PCM interface at 24-bit (over 32-bit/256fs I2S) so Alt 1 & Alt 2 switch seamlessly. */
    const uint8_t hw_bits = (cfg.uac_version == 2U) ? 24U : cfg.bit_depth;
    (void)board_init_audio(&cfg, hw_bits);

    ESP_ERROR_CHECK(uac1_device_init(cfg.uac_version, cfg.sample_rate_hz, cfg.bit_depth, cfg.volume_pct));

    ESP_LOGI(TAG, "ESP Audio Link running (UAC %u.0, %lu Hz, %u-bit, jack=%s, bypass=%s)",
             cfg.uac_version, (unsigned long)cfg.sample_rate_hz, cfg.bit_depth,
             cfg.hp_jack == APP_HP_JACK_CTIA ? "CTIA" : "TRS/OMTP",
             cfg.analog_bypass ? "ON" : "OFF");
}
