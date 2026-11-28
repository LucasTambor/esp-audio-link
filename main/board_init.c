#include "board_init.h"

#include "app_config.h"
#include "audio_module.h"
#include "bsp/display.h"
#include "bsp/esp-bsp.h"
#include "bsp/touch.h"
#include "driver/gpio.h"
#include "es8388_audio.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "esp_lv_adapter.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/i2c_ll.h"

static const char *TAG = "board_init";

/* 7 * 25 ns = 175 ns hardware I2C glitch filter rejects 12.288 MHz MCLK crosstalk. */
#define BOARD_I2C_GLITCH_FILTER_CNT 7
#define BOARD_AUDIO_I2C_HZ          50000U

#define DISPLAY_DRAW_BUF_ROWS 30
#define DISPLAY_LVGL_PRIO     5
#define DISPLAY_LVGL_CORE     1
#define DISPLAY_LVGL_STACK    8192

/* M5Stack Module Audio (M144) stacked on CoreS3 M-Bus with DIP Switch S1 = Configuration B */
static const i2s_std_gpio_config_t s_m144_cfg_b_pins = {
    .mclk = GPIO_NUM_7,  /* M-Bus Pin 22 */
    .bclk = GPIO_NUM_0,  /* M-Bus Pin 24 */
    .ws = GPIO_NUM_6,    /* M-Bus Pin 21 */
    .dout = GPIO_NUM_13, /* M-Bus Pin 23 */
    .din = GPIO_NUM_14,  /* M-Bus Pin 26 */
};

static void apply_i2c_pullups_and_glitch_filter(void)
{
    (void)gpio_pullup_en(BSP_I2C_SDA);
    (void)gpio_pullup_en(BSP_I2C_SCL);
    i2c_dev_t *hw = I2C_LL_GET_HW(BSP_I2C_NUM);
    i2c_ll_master_set_filter(hw, BOARD_I2C_GLITCH_FILTER_CNT);
    i2c_ll_update(hw);
}

static void apply_stm32_jack_mux(const app_audio_state_t *cfg)
{
    if (!app_config_is_module_ready() || cfg == NULL) {
        return;
    }
    const bool omtp = (cfg->hp_jack == APP_HP_JACK_TRS_OMTP);
    const bool mic_bias = (cfg->in_source == APP_IN_SRC_TRS_MIC);
    const bool hs_mic = (cfg->in_source == APP_IN_SRC_TRRS_MIC);

    (void)audio_module_set_headset_mic(hs_mic);
    (void)audio_module_set_mic_bias(mic_bias);
    (void)audio_module_set_hp_omtp(omtp);
}

esp_err_t board_init_i2c_and_rails(void)
{
    esp_err_t err = bsp_i2c_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bsp_i2c_init failed: %s", esp_err_to_name(err));
        return err;
    }
    apply_i2c_pullups_and_glitch_filter();

    /* Power down CoreS3 onboard AW88298 speaker, ES7210 mic, and USB OTG 5V VBUS output.
     * This prevents GPIO0/13/14 contention with M144 and prevents back-powering USB host VBUS. */
    (void)bsp_feature_enable(BSP_FEATURE_SPEAKER, false);
    (void)bsp_feature_enable(BSP_FEATURE_MIC, false);
    (void)bsp_feature_enable(BSP_FEATURE_USB, false);

    /* Keep SY7088 5V boost (AW9523 P0_1 BUS_OUT_EN, P1_7 BOOST_EN) disabled to eliminate
     * boost converter ripple on the 3.3V audio rail. */
    esp_io_expander_handle_t io_exp = bsp_io_expander_init();
    if (io_exp != NULL) {
        const uint32_t boost_pins = IO_EXPANDER_PIN_NUM_1 | IO_EXPANDER_PIN_NUM_15;
        (void)esp_io_expander_set_dir(io_exp, boost_pins, IO_EXPANDER_OUTPUT);
        (void)esp_io_expander_set_level(io_exp, boost_pins, 0);
    }

    /* Pull microSD CS (GPIO4) high before SPI3 LCD clocks start on shared SPI3 pins. */
    (void)gpio_pullup_en(BSP_SD_SPI_CS);

    ESP_LOGI(TAG, "CoreS3 I2C (%d/%d) + rails isolated for USB Device + M144 Audio",
             BSP_I2C_SDA, BSP_I2C_SCL);
    return ESP_OK;
}

esp_err_t board_init_audio(const app_audio_state_t *cfg, uint8_t hw_bits)
{
    if (cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    if (bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t mod_err = audio_module_init(bus);
    if (mod_err == ESP_OK) {
        app_config_set_module_ready(true);
        apply_stm32_jack_mux(cfg);
        board_poll_hp_inserted();
        ESP_LOGI(TAG, "M144 STM32G030 (0x33) ready: HP=%s, IN=%u",
                 cfg->hp_jack == APP_HP_JACK_CTIA ? "CTIA" : "TRS/OMTP",
                 (unsigned)cfg->in_source);
    } else {
        app_config_set_module_ready(false);
        ESP_LOGW(TAG, "M144 STM32G030 (0x33) not responding (%s)", esp_err_to_name(mod_err));
    }

    const es8388_audio_config_t audio_cfg = {
        .i2c_bus = bus,
        .codec_i2c_addr_8bit = ES8388_AUDIO_DEFAULT_ADDR_8BIT,
        .i2s_port = I2S_NUM_0,
        .pins = s_m144_cfg_b_pins,
        .sample_rate_hz = cfg->sample_rate_hz,
        .bit_depth = hw_bits,
        .dma_desc_num = 8,
        .dma_frame_num = 48,
        .initial_volume_pct = cfg->volume_pct,
        .initial_in_gain_db = cfg->in_gain_db,
        .initial_bypass = cfg->analog_bypass,
        .out_mode = cfg->out_mode,
        .in_ch = cfg->in_ch,
        .i2c_speed_hz = BOARD_AUDIO_I2C_HZ,
        .low_drive_strength = true,
    };

    esp_err_t err = es8388_audio_open(&audio_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ES8388 open failed (%s) - check M144 seating & DIP S1 = Config B",
                 esp_err_to_name(err));
        app_config_set_codec_ready(false);
        return err;
    }

    app_config_set_codec_ready(true);
    return ESP_OK;
}

void board_apply_io_config(const app_audio_state_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    apply_stm32_jack_mux(cfg);
    if (app_config_is_codec_ready()) {
        (void)es8388_audio_set_output_mode(cfg->out_mode);
        (void)es8388_audio_set_input_channel(cfg->in_ch);
        (void)es8388_audio_set_input_gain_db(cfg->in_gain_db);
    }
}

void board_poll_hp_inserted(void)
{
    if (!app_config_is_module_ready()) {
        return;
    }
    bool inserted = false;
    if (audio_module_headphone_inserted(&inserted) == ESP_OK) {
        app_config_set_hp_inserted(inserted);
    }
}

lv_display_t *board_init_display(void)
{
    const bsp_display_config_t hw_cfg = {
        .max_transfer_sz = BSP_LCD_H_RES * DISPLAY_DRAW_BUF_ROWS * sizeof(uint16_t),
    };
    bsp_lcd_handles_t handles = {0};
    esp_err_t err = bsp_display_new_with_handles(&hw_cfg, &handles);
    if (err != ESP_OK || handles.panel == NULL) {
        ESP_LOGE(TAG, "bsp_display_new_with_handles failed: %s", esp_err_to_name(err));
        return NULL;
    }
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(handles.panel, true));

    esp_lv_adapter_config_t adapter_cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG();
    adapter_cfg.task_priority = DISPLAY_LVGL_PRIO;
    adapter_cfg.task_core_id = DISPLAY_LVGL_CORE;
    adapter_cfg.task_stack_size = DISPLAY_LVGL_STACK;
    adapter_cfg.stack_in_psram = true;

    err = esp_lv_adapter_init(&adapter_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lv_adapter_init failed: %s", esp_err_to_name(err));
        return NULL;
    }

    esp_lv_adapter_display_config_t disp_cfg = ESP_LV_ADAPTER_DISPLAY_SPI_WITHOUT_PSRAM_DEFAULT_CONFIG(
        handles.panel, handles.io, BSP_LCD_H_RES, BSP_LCD_V_RES, ESP_LV_ADAPTER_ROTATE_0);
    disp_cfg.profile.buffer_height = DISPLAY_DRAW_BUF_ROWS;
    disp_cfg.profile.require_double_buffer = true;

    lv_display_t *disp = esp_lv_adapter_register_display(&disp_cfg);
    if (disp == NULL) {
        ESP_LOGE(TAG, "esp_lv_adapter_register_display failed");
        return NULL;
    }

    esp_lcd_touch_handle_t touch = NULL;
    if (bsp_touch_new(NULL, &touch) == ESP_OK && touch != NULL) {
        const esp_lv_adapter_touch_config_t touch_cfg = ESP_LV_ADAPTER_TOUCH_DEFAULT_CONFIG(disp, touch);
        if (esp_lv_adapter_register_touch(&touch_cfg) == NULL) {
            ESP_LOGW(TAG, "FT6336 touch registration failed");
        }
    } else {
        ESP_LOGW(TAG, "FT6336 touch init failed");
    }

    ESP_ERROR_CHECK(esp_lv_adapter_start());
    (void)bsp_display_brightness_set(90);

    ESP_LOGI(TAG, "CoreS3 320x240 LCD + touch active on Core %d (prio %d)",
             DISPLAY_LVGL_CORE, DISPLAY_LVGL_PRIO);
    return disp;
}
