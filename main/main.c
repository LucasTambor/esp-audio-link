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

    /* Bring up M144 ES8388 + I2S0 before enumerating USB UAC 1.0 device. */
    (void)board_init_audio(cfg.sample_rate_hz, cfg.bit_depth, cfg.volume_pct, cfg.analog_bypass);

    ESP_ERROR_CHECK(uac1_device_init(cfg.sample_rate_hz, cfg.bit_depth, cfg.volume_pct));

    ESP_LOGI(TAG, "ESP Audio Link running (%lu Hz, %u-bit, bypass=%s)",
             (unsigned long)cfg.sample_rate_hz, cfg.bit_depth,
             cfg.analog_bypass ? "ON" : "OFF");
}
