#include "es8388_audio.h"

#include <string.h>

#include "audio_codec_ctrl_if.h"
#include "es8388_codec.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "es8388_audio";

#define ES8388_I2C_DEFAULT_HZ  50000U
#define ES8388_I2C_TIMEOUT_MS  100
#define ES8388_I2C_MAX_RETRIES 4
#define ES8388_I2C_RETRY_US    1500

/* ES8388 registers not updated or overridden by esp_codec_dev */
#define ES8388_REG_DACPOWER     0x04
#define ES8388_REG_ADCCONTROL5  0x0D
#define ES8388_REG_ADCCONTROL10 0x12
#define ES8388_REG_DACCONTROL2  0x18
#define ES8388_REG_DACCONTROL6  0x1C
#define ES8388_REG_DACCONTROL16 0x26
#define ES8388_REG_DACCONTROL17 0x27
#define ES8388_REG_DACCONTROL20 0x2A
#define ES8388_REG_DACCONTROL24 0x2E
#define ES8388_REG_DACCONTROL25 0x2F
#define ES8388_REG_DACCONTROL26 0x30
#define ES8388_REG_DACCONTROL27 0x31

/* Single-speed MCLK/LRCK ratios */
#define ES8388_FSRATIO_256 0x02
#define ES8388_FSRATIO_384 0x03

/* ClickFree enabled (bit 3), normal 0-deg stereo polarity on LOUT1/ROUT1 */
#define ES8388_DAC6_CLICKFREE_STEREO 0x08

/* LOUT1/ROUT1 enabled (bits 5:4), unused LOUT2/ROUT2 powered off */
#define ES8388_DACPOWER_LOUT1_ROUT1 0x30
#define ES8388_DACPOWER_OUT_OFF     0x00

/* Mixer routing for USB DAC vs post-PGA analog loopback */
#define ES8388_MIXSEL_LIN1_RIN1 0x00
#define ES8388_MIXSEL_POST_PGA  0x1B
#define ES8388_MIXER_DAC_0DB    0x90
#define ES8388_MIXER_ANALOG_0DB 0x50

typedef struct {
    audio_codec_ctrl_if_t base;
    i2c_master_dev_handle_t dev_handle;
    uint8_t addr_8bit;
    bool is_open;
} hardened_i2c_ctrl_t;

static hardened_i2c_ctrl_t s_i2c_ctrl;
static const audio_codec_ctrl_if_t *s_ctrl_if = NULL;
static esp_codec_dev_handle_t s_dev = NULL;
static SemaphoreHandle_t s_ctrl_mutex = NULL;

static bool s_dev_opened = false;
static uint32_t s_sample_rate_hz = 48000;
static uint8_t s_bit_depth = 16;
static float s_adc_gain_db = 0.0f;
static int s_volume_pct = 80;
static bool s_muted = false;
static bool s_analog_bypass = false;

static int ctrl_open(const audio_codec_ctrl_if_t *ctrl, void *cfg, int cfg_size)
{
    (void)ctrl;
    (void)cfg;
    (void)cfg_size;
    return ESP_CODEC_DEV_OK;
}

static bool ctrl_is_open(const audio_codec_ctrl_if_t *ctrl)
{
    const hardened_i2c_ctrl_t *c = (const hardened_i2c_ctrl_t *)ctrl;
    return c != NULL && c->is_open;
}

static int ctrl_read_reg(const audio_codec_ctrl_if_t *ctrl, int reg, int reg_len, void *data, int data_len)
{
    const hardened_i2c_ctrl_t *c = (const hardened_i2c_ctrl_t *)ctrl;
    if (c == NULL || !c->is_open || data == NULL || reg_len <= 0 || reg_len > 2 || data_len <= 0) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }

    uint8_t reg_buf[2] = {0};
    if (reg_len == 2) {
        reg_buf[0] = (uint8_t)((reg >> 8) & 0xFF);
        reg_buf[1] = (uint8_t)(reg & 0xFF);
    } else {
        reg_buf[0] = (uint8_t)(reg & 0xFF);
    }

    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < ES8388_I2C_MAX_RETRIES; ++attempt) {
        err = i2c_master_transmit_receive(c->dev_handle, reg_buf, (size_t)reg_len, (uint8_t *)data,
                                          (size_t)data_len, ES8388_I2C_TIMEOUT_MS);
        if (err == ESP_OK) {
            return ESP_CODEC_DEV_OK;
        }
        esp_rom_delay_us(ES8388_I2C_RETRY_US);
    }

    ESP_LOGE(TAG, "I2C read reg 0x%02x failed: %s", reg, esp_err_to_name(err));
    return ESP_CODEC_DEV_READ_FAIL;
}

static int ctrl_write_reg(const audio_codec_ctrl_if_t *ctrl, int reg, int reg_len, void *data, int data_len)
{
    const hardened_i2c_ctrl_t *c = (const hardened_i2c_ctrl_t *)ctrl;
    const int total_len = reg_len + data_len;
    if (c == NULL || !c->is_open || data == NULL || reg_len <= 0 || reg_len > 2 || data_len <= 0 || total_len > 4) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }

    uint8_t write_buf[4] = {0};
    int idx = 0;
    if (reg_len == 2) {
        write_buf[idx++] = (uint8_t)((reg >> 8) & 0xFF);
        write_buf[idx++] = (uint8_t)(reg & 0xFF);
    } else {
        write_buf[idx++] = (uint8_t)(reg & 0xFF);
    }
    memcpy(&write_buf[idx], data, (size_t)data_len);

    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < ES8388_I2C_MAX_RETRIES; ++attempt) {
        err = i2c_master_transmit(c->dev_handle, write_buf, (size_t)total_len, ES8388_I2C_TIMEOUT_MS);
        if (err == ESP_OK) {
            return ESP_CODEC_DEV_OK;
        }
        esp_rom_delay_us(ES8388_I2C_RETRY_US);
    }

    ESP_LOGE(TAG, "I2C write reg 0x%02x failed: %s", reg, esp_err_to_name(err));
    return ESP_CODEC_DEV_WRITE_FAIL;
}

static int ctrl_close(const audio_codec_ctrl_if_t *ctrl)
{
    hardened_i2c_ctrl_t *c = (hardened_i2c_ctrl_t *)ctrl;
    if (c == NULL) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }
    if (c->dev_handle != NULL) {
        (void)i2c_master_bus_rm_device(c->dev_handle);
        c->dev_handle = NULL;
    }
    c->is_open = false;
    return ESP_CODEC_DEV_OK;
}

static const audio_codec_ctrl_if_t *open_hardened_i2c_ctrl(const es8388_audio_config_t *cfg)
{
    if (s_i2c_ctrl.is_open && s_i2c_ctrl.dev_handle != NULL) {
        (void)i2c_master_bus_rm_device(s_i2c_ctrl.dev_handle);
        s_i2c_ctrl.dev_handle = NULL;
        s_i2c_ctrl.is_open = false;
    }

    const uint32_t speed_hz = cfg->i2c_speed_hz > 0 ? cfg->i2c_speed_hz : ES8388_I2C_DEFAULT_HZ;
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = (uint16_t)(cfg->codec_i2c_addr_8bit >> 1),
        .scl_speed_hz = speed_hz,
    };
    if (i2c_master_bus_add_device(cfg->i2c_bus, &dev_cfg, &s_i2c_ctrl.dev_handle) != ESP_OK) {
        return NULL;
    }

    s_i2c_ctrl.base.open = ctrl_open;
    s_i2c_ctrl.base.is_open = ctrl_is_open;
    s_i2c_ctrl.base.read_reg = ctrl_read_reg;
    s_i2c_ctrl.base.write_reg = ctrl_write_reg;
    s_i2c_ctrl.base.close = ctrl_close;
    s_i2c_ctrl.addr_8bit = cfg->codec_i2c_addr_8bit;
    s_i2c_ctrl.is_open = true;
    return &s_i2c_ctrl.base;
}

static void apply_low_drive_strength(const i2s_std_gpio_config_t *pins)
{
    const gpio_num_t out_pins[4] = {pins->mclk, pins->bclk, pins->ws, pins->dout};
    for (size_t i = 0; i < 4; ++i) {
        if (out_pins[i] >= 0) {
            (void)gpio_set_drive_capability(out_pins[i], GPIO_DRIVE_CAP_0);
        }
    }
}

static esp_err_t write_codec_reg_locked(uint8_t reg, uint8_t val)
{
    if (s_ctrl_if == NULL || s_ctrl_if->write_reg == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return s_ctrl_if->write_reg(s_ctrl_if, reg, 1, &val, 1) == ESP_CODEC_DEV_OK ? ESP_OK : ESP_FAIL;
}

static esp_err_t apply_output_gain_locked(void)
{
    if (s_muted || s_volume_pct <= 0) {
        if (write_codec_reg_locked(ES8388_REG_DACCONTROL24, 0x00) != ESP_OK ||
            write_codec_reg_locked(ES8388_REG_DACCONTROL25, 0x00) != ESP_OK ||
            write_codec_reg_locked(ES8388_REG_DACPOWER, ES8388_DACPOWER_OUT_OFF) != ESP_OK) {
            return ESP_FAIL;
        }
        return ESP_OK;
    }

    /* Map 1..100% across ES8388 analog headphone volume 0x00..0x1E (-45 dB .. 0 dB). */
    const uint8_t vol_reg = (uint8_t)((s_volume_pct * 0x1E + 50) / 100);
    if (write_codec_reg_locked(ES8388_REG_DACCONTROL24, vol_reg) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL25, vol_reg) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACPOWER, ES8388_DACPOWER_LOUT1_ROUT1) != ESP_OK) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t apply_bypass_locked(void)
{
    const uint8_t mixsel = s_analog_bypass ? ES8388_MIXSEL_POST_PGA : ES8388_MIXSEL_LIN1_RIN1;
    const uint8_t mixer = s_analog_bypass ? ES8388_MIXER_ANALOG_0DB : ES8388_MIXER_DAC_0DB;

    if (write_codec_reg_locked(ES8388_REG_DACCONTROL16, mixsel) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL17, mixer) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL20, mixer) != ESP_OK) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t open_stream_format_locked(uint32_t sample_rate_hz, uint8_t bit_depth)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (bit_depth != 16 && bit_depth != 24) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_dev_opened) {
        (void)esp_codec_dev_close(s_dev);
        s_dev_opened = false;
    }

    const int mclk_mult = (bit_depth == 24) ? 384 : 256;
    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = bit_depth,
        .channel = 2,
        .sample_rate = sample_rate_hz,
        .mclk_multiple = mclk_mult,
    };

    if (esp_codec_dev_open(s_dev, &fs) != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "esp_codec_dev_open(%lu Hz, %u-bit) failed", (unsigned long)sample_rate_hz, bit_depth);
        return ESP_FAIL;
    }
    s_dev_opened = true;

    /* Keep digital DAC gain at 0 dB (100%) to preserve full converter dynamic range;
     * headphone output volume is controlled in the analog output stage (0x2E/0x2F). */
    (void)esp_codec_dev_set_out_vol(s_dev, 100);
    (void)esp_codec_dev_set_in_gain(s_dev, s_adc_gain_db);

    /* Synchronize ES8388 internal MCLK/LRCK FsRatio (esp_codec_dev leaves 0x0D/0x18 at 256fs). */
    const uint8_t fs_ratio = (bit_depth == 24) ? ES8388_FSRATIO_384 : ES8388_FSRATIO_256;
    if (write_codec_reg_locked(ES8388_REG_ADCCONTROL5, fs_ratio) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL2, fs_ratio) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL10, 0x00) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL6, ES8388_DAC6_CLICKFREE_STEREO) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL26, 0x00) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL27, 0x00) != ESP_OK ||
        apply_bypass_locked() != ESP_OK ||
        apply_output_gain_locked() != ESP_OK) {
        return ESP_FAIL;
    }

    s_sample_rate_hz = sample_rate_hz;
    s_bit_depth = bit_depth;

    ESP_LOGI(TAG, "ES8388 ready: %lu Hz, %u-bit stereo, MCLK %dfs, vol %d%%%s, bypass=%s",
             (unsigned long)s_sample_rate_hz, s_bit_depth, mclk_mult, s_volume_pct,
             s_muted ? " (muted)" : "", s_analog_bypass ? "ON" : "OFF");
    return ESP_OK;
}

esp_err_t es8388_audio_open(const es8388_audio_config_t *cfg)
{
    if (cfg == NULL || cfg->i2c_bus == NULL || cfg->sample_rate_hz == 0 ||
        (cfg->bit_depth != 16 && cfg->bit_depth != 24) ||
        cfg->dma_desc_num <= 0 || cfg->dma_frame_num <= 0) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_ctrl_mutex == NULL) {
        s_ctrl_mutex = xSemaphoreCreateMutex();
        if (s_ctrl_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    const audio_codec_ctrl_if_t *ctrl_if = open_hardened_i2c_ctrl(cfg);
    if (ctrl_if == NULL) {
        return ESP_FAIL;
    }

    /* Probe ES8388 via synchronous register read to leave I2C FSM clean on NACK. */
    uint8_t probe_reg = 0x00;
    uint8_t probe_val = 0x00;
    esp_err_t probe_err = ESP_ERR_NOT_FOUND;
    for (int attempt = 0; attempt < 2; ++attempt) {
        probe_err = i2c_master_transmit_receive(s_i2c_ctrl.dev_handle, &probe_reg, 1, &probe_val, 1,
                                                ES8388_I2C_TIMEOUT_MS);
        if (probe_err == ESP_OK) {
            break;
        }
        esp_rom_delay_us(ES8388_I2C_RETRY_US);
    }
    if (probe_err != ESP_OK) {
        (void)ctrl_close(ctrl_if);
        return ESP_ERR_NOT_FOUND;
    }

    es8388_codec_cfg_t codec_cfg = {
        .ctrl_if = ctrl_if,
        .gpio_if = NULL,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .master_mode = false,
        .pa_pin = -1,
    };
    const audio_codec_if_t *codec_if = es8388_codec_new(&codec_cfg);
    if (codec_if == NULL) {
        return ESP_FAIL;
    }

    i2s_chan_handle_t tx = NULL;
    i2s_chan_handle_t rx = NULL;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(cfg->i2s_port, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = cfg->dma_desc_num;
    chan_cfg.dma_frame_num = cfg->dma_frame_num;
    chan_cfg.auto_clear = true;
    esp_err_t err = i2s_new_channel(&chan_cfg, &tx, &rx);
    if (err != ESP_OK) {
        return err;
    }

    const i2s_data_bit_width_t width =
        (cfg->bit_depth == 24) ? I2S_DATA_BIT_WIDTH_24BIT : I2S_DATA_BIT_WIDTH_16BIT;
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(cfg->sample_rate_hz),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(width, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = cfg->pins,
    };
    std_cfg.clk_cfg.mclk_multiple =
        (cfg->bit_depth == 24) ? I2S_MCLK_MULTIPLE_384 : I2S_MCLK_MULTIPLE_256;

    err = i2s_channel_init_std_mode(tx, &std_cfg);
    if (err != ESP_OK) {
        return err;
    }
    err = i2s_channel_init_std_mode(rx, &std_cfg);
    if (err != ESP_OK) {
        return err;
    }
    if (cfg->low_drive_strength) {
        apply_low_drive_strength(&cfg->pins);
    }

    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = cfg->i2s_port,
        .rx_handle = rx,
        .tx_handle = tx,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&i2s_cfg);
    if (data_if == NULL) {
        return ESP_FAIL;
    }

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if = codec_if,
        .data_if = data_if,
    };
    s_dev = esp_codec_dev_new(&dev_cfg);
    if (s_dev == NULL) {
        return ESP_FAIL;
    }

    s_ctrl_if = ctrl_if;
    s_adc_gain_db = cfg->adc_gain_db;
    s_volume_pct = (cfg->initial_volume_pct < 0) ? 0 : (cfg->initial_volume_pct > 100 ? 100 : cfg->initial_volume_pct);

    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    err = open_stream_format_locked(cfg->sample_rate_hz, cfg->bit_depth);
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

bool es8388_audio_is_open(void)
{
    return s_dev != NULL && s_dev_opened;
}

esp_err_t es8388_audio_reconfigure(uint32_t sample_rate_hz, uint8_t bit_depth)
{
    if (s_dev == NULL || s_ctrl_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    const esp_err_t err = open_stream_format_locked(sample_rate_hz, bit_depth);
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

esp_err_t es8388_audio_read(void *buf, size_t len_bytes)
{
    if (!s_dev_opened || buf == NULL || len_bytes == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_codec_dev_read(s_dev, buf, (int)len_bytes) == ESP_CODEC_DEV_OK ? ESP_OK : ESP_FAIL;
}

esp_err_t es8388_audio_write(const void *buf, size_t len_bytes)
{
    if (!s_dev_opened || buf == NULL || len_bytes == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_codec_dev_write(s_dev, (void *)buf, (int)len_bytes) == ESP_CODEC_DEV_OK ? ESP_OK : ESP_FAIL;
}

esp_err_t es8388_audio_set_analog_bypass(bool enabled)
{
    if (s_ctrl_mutex == NULL || !s_dev_opened) {
        s_analog_bypass = enabled;
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    s_analog_bypass = enabled;
    const esp_err_t err = apply_bypass_locked();
    xSemaphoreGive(s_ctrl_mutex);
    ESP_LOGI(TAG, "Analog bypass loopback: %s", enabled ? "ENABLED" : "DISABLED");
    return err;
}

bool es8388_audio_get_analog_bypass(void)
{
    return s_analog_bypass;
}

esp_err_t es8388_audio_set_volume(int volume_pct)
{
    if (volume_pct < 0) {
        volume_pct = 0;
    } else if (volume_pct > 100) {
        volume_pct = 100;
    }
    if (s_ctrl_mutex == NULL || !s_dev_opened) {
        s_volume_pct = volume_pct;
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    s_volume_pct = volume_pct;
    const esp_err_t err = apply_output_gain_locked();
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

int es8388_audio_get_volume(void)
{
    return s_volume_pct;
}

esp_err_t es8388_audio_set_mute(bool muted)
{
    if (s_ctrl_mutex == NULL || !s_dev_opened) {
        s_muted = muted;
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    s_muted = muted;
    const esp_err_t err = apply_output_gain_locked();
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

bool es8388_audio_get_mute(void)
{
    return s_muted;
}
