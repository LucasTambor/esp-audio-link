#include "es8388_audio.h"

#include <string.h>

#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "es8388_audio";

#define ES8388_I2C_DEFAULT_HZ  50000U
#define ES8388_I2C_TIMEOUT_MS  100
#define ES8388_I2C_MAX_RETRIES 4
#define ES8388_I2C_RETRY_US    1500
#define ES8388_I2S_TIMEOUT_MS  1000
#define ES8388_MAX_IO_SAMPLES  192U /* 96 stereo frames * 2 channels */

/* ES8388 register map */
#define ES8388_REG_CONTROL1     0x00
#define ES8388_REG_CONTROL2     0x01
#define ES8388_REG_CHIPPOWER    0x02
#define ES8388_REG_ADCPOWER     0x03
#define ES8388_REG_DACPOWER     0x04
#define ES8388_REG_MASTERMODE   0x08
#define ES8388_REG_ADCCONTROL1  0x09
#define ES8388_REG_ADCCONTROL2  0x0A
#define ES8388_REG_ADCCONTROL3  0x0B
#define ES8388_REG_ADCCONTROL4  0x0C
#define ES8388_REG_ADCCONTROL5  0x0D
#define ES8388_REG_ADCCONTROL6  0x0E
#define ES8388_REG_ADCCONTROL7  0x0F
#define ES8388_REG_ADCCONTROL8  0x10
#define ES8388_REG_ADCCONTROL9  0x11
#define ES8388_REG_ADCCONTROL10 0x12
#define ES8388_REG_DACCONTROL1  0x17
#define ES8388_REG_DACCONTROL2  0x18
#define ES8388_REG_DACCONTROL3  0x19
#define ES8388_REG_DACCONTROL4  0x1A
#define ES8388_REG_DACCONTROL5  0x1B
#define ES8388_REG_DACCONTROL6  0x1C
#define ES8388_REG_DACCONTROL7  0x1D
#define ES8388_REG_DACCONTROL16 0x26
#define ES8388_REG_DACCONTROL17 0x27
#define ES8388_REG_DACCONTROL20 0x2A
#define ES8388_REG_DACCONTROL21 0x2B
#define ES8388_REG_DACCONTROL23 0x2D
#define ES8388_REG_DACCONTROL24 0x2E
#define ES8388_REG_DACCONTROL25 0x2F
#define ES8388_REG_DACCONTROL26 0x30
#define ES8388_REG_DACCONTROL27 0x31

/* Single-speed 256fs MCLK/LRCK ratio (matches 64-BCLK 32-bit stereo I2S at MCLK/4) */
#define ES8388_FSRATIO_256 0x02U

/* DACPOWER: LOUT1/ROUT1 enabled (bits 5:4), DACL/DACR powered up (bits 7:6 = 0).
 * LOUT2/ROUT2 (bits 3:2) MUST stay 0 on M144 because pins 14 & 15 are tied to AGND. */
#define ES8388_DACPOWER_LOUT1_ROUT1 0x30U
#define ES8388_DACPOWER_OFF         0xC0U

/* Full 0 dB (0x1E) analog headphone output range (-45 dB .. 0 dB across 0x00..0x1E). */
#define ES8388_OUTVOL_MAX_0DB 0x1EU

/* ES8388 hw_bypass mixer registers (DACCONTROL16/17/20):
 * M144 J1 has R9 = 22 kOhm in series with ES8388's 20 kOhm LIN1 input (-6.45 dB passive divider).
 * Setting LI2LOVOL/RI2ROVOL = 000 (+6 dB -> 0x40) restores unity (-0.45 dB) analog bypass gain. */
#define ES8388_MIXSEL_LIN1_RIN1     0x00U
#define ES8388_MIXSEL_POST_PGA      0x1BU
#define ES8388_MIXER_DAC_0DB        0x90U
#define ES8388_MIXER_ANALOG_PLUS6DB 0x40U

static i2c_master_dev_handle_t s_i2c_dev = NULL;
static i2s_chan_handle_t s_tx_chan = NULL;
static i2s_chan_handle_t s_rx_chan = NULL;
static SemaphoreHandle_t s_ctrl_mutex = NULL;

static bool s_dev_opened = false;
static uint32_t s_sample_rate_hz = 48000;
static uint8_t s_bit_depth = 24;
static uint8_t s_in_gain_db = 0;
static es8388_out_mode_t s_out_mode = ES8388_OUT_STEREO;
static es8388_in_ch_t s_in_ch = ES8388_IN_STEREO;
static int s_volume_pct = 80;
static bool s_muted = false;
static bool s_analog_bypass = false;

static int32_t s_tx_i2s_buf[ES8388_MAX_IO_SAMPLES];
static int32_t s_rx_i2s_buf[ES8388_MAX_IO_SAMPLES];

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
    if (s_i2c_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t buf[2] = {reg, val};
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < ES8388_I2C_MAX_RETRIES; ++attempt) {
        err = i2c_master_transmit(s_i2c_dev, buf, sizeof(buf), ES8388_I2C_TIMEOUT_MS);
        if (err == ESP_OK) {
            return ESP_OK;
        }
        esp_rom_delay_us(ES8388_I2C_RETRY_US);
    }
    ESP_LOGE(TAG, "I2C write reg 0x%02x failed: %s", reg, esp_err_to_name(err));
    return err;
}

static esp_err_t apply_input_gain_locked(void)
{
    uint8_t step = (uint8_t)((s_in_gain_db + 1U) / 3U);
    if (step > 8U) {
        step = 8U;
    }
    const uint8_t reg_val = (uint8_t)((step << 4) | step);
    return write_codec_reg_locked(ES8388_REG_ADCCONTROL1, reg_val);
}

static esp_err_t apply_input_channel_locked(void)
{
    /* DATSEL[7:6] selects stereo/mono-L/mono-R/swap; ADCWL[4:2]=000 (24-bit I2S inside 64-BCLK frame). */
    const uint8_t reg_val = (uint8_t)(((uint8_t)s_in_ch & 0x03U) << 6);
    return write_codec_reg_locked(ES8388_REG_ADCCONTROL4, reg_val);
}

static esp_err_t apply_output_mode_locked(void)
{
    const bool lr_swap = (s_out_mode == ES8388_OUT_SWAP_LR);
    const bool mono = (s_out_mode == ES8388_OUT_MONO) || (s_out_mode == ES8388_OUT_MONO_INVR);
    const bool inv_r = (s_out_mode == ES8388_OUT_MONO_INVR);

    /* DACLRSWAP[7], DACWL[5:3]=000 (24-bit I2S inside 64-BCLK frame), DACFORMAT[2:1]=00 (Philips I2S) */
    const uint8_t dac1 = lr_swap ? 0x80U : 0x00U;
    /* ClickFree[3]=1, DAC_invR[4] */
    const uint8_t dac6 = (uint8_t)(0x08U | (inv_r ? 0x10U : 0x00U));
    /* Mono[5]=(L+R)/2 */
    const uint8_t dac7 = mono ? 0x20U : 0x00U;

    if (write_codec_reg_locked(ES8388_REG_DACCONTROL1, dac1) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL6, dac6) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL7, dac7) != ESP_OK) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t apply_bypass_locked(void)
{
    /* 0x26 = 0x1B (post-PGA) when ON, 0x00 (LIN1/RIN1) when OFF.
     * 0x27/0x2A = 0x40 (+6 dB analog mixer gain to compensate R9 22k/20k input divider) when ON,
     * 0x90 (DAC 0 dB, analog muted) when OFF. */
    const uint8_t mixsel = s_analog_bypass ? ES8388_MIXSEL_POST_PGA : ES8388_MIXSEL_LIN1_RIN1;
    const uint8_t mixer = s_analog_bypass ? ES8388_MIXER_ANALOG_PLUS6DB : ES8388_MIXER_DAC_0DB;

    if (write_codec_reg_locked(ES8388_REG_DACCONTROL16, mixsel) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL17, mixer) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL20, mixer) != ESP_OK) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t apply_output_gain_locked(void)
{
    if (s_muted || s_volume_pct <= 0) {
        if (write_codec_reg_locked(ES8388_REG_DACCONTROL3, 0x04U) != ESP_OK ||
            write_codec_reg_locked(ES8388_REG_DACCONTROL24, 0x00U) != ESP_OK ||
            write_codec_reg_locked(ES8388_REG_DACCONTROL25, 0x00U) != ESP_OK ||
            write_codec_reg_locked(ES8388_REG_DACPOWER, ES8388_DACPOWER_OFF) != ESP_OK) {
            return ESP_FAIL;
        }
        return ESP_OK;
    }

    /* Map 1..100% across 0x00..0x1E (-45 dB .. 0 dB). */
    const uint8_t vol_reg = (uint8_t)((s_volume_pct * ES8388_OUTVOL_MAX_0DB + 50) / 100);
    if (write_codec_reg_locked(ES8388_REG_DACPOWER, ES8388_DACPOWER_LOUT1_ROUT1) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL24, vol_reg) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL25, vol_reg) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL3, 0x00U) != ESP_OK) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t init_codec_registers_locked(void)
{
    /* Soft-reset all ES8388 registers to factory defaults while live 256fs MCLK runs. */
    if (write_codec_reg_locked(ES8388_REG_CONTROL1, 0x80U) != ESP_OK) {
        return ESP_FAIL;
    }
    esp_rom_delay_us(2000);
    if (write_codec_reg_locked(ES8388_REG_CONTROL1, 0x00U) != ESP_OK) {
        return ESP_FAIL;
    }

    /* Match esp-nam / es8388_open() reference, bias, and power configuration:
     * - CONTROL2 (0x01) = 0x50
     * - CONTROL1 (0x00) = 0x12 (SameFs=1, Enfr=0, VMIDSEL=10 500 kOhm high-PSRR VMID divider) */
    if (write_codec_reg_locked(ES8388_REG_DACCONTROL3, 0x04U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_CONTROL2, 0x50U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_CHIPPOWER, 0xF3U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_MASTERMODE, 0x00U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACPOWER, ES8388_DACPOWER_OFF) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_CONTROL1, 0x12U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL21, 0x80U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL23, 0x00U) != ESP_OK) {
        return ESP_FAIL;
    }

    /* DAC path: 256fs, 0 dB digital vol, LOUT2/ROUT2 permanently muted & powered off */
    if (write_codec_reg_locked(ES8388_REG_DACCONTROL2, ES8388_FSRATIO_256) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL4, 0x00U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL5, 0x00U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL26, 0x00U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_DACCONTROL27, 0x00U) != ESP_OK ||
        apply_output_mode_locked() != ESP_OK ||
        apply_bypass_locked() != ESP_OK) {
        return ESP_FAIL;
    }

    /* ADC path: LIN1/RIN1, 256fs, HPF ON, 0 dB digital vol, ALC OFF, ADCPOWER = 0x00 (same as esp-nam) */
    if (write_codec_reg_locked(ES8388_REG_ADCPOWER, 0xFFU) != ESP_OK ||
        apply_input_gain_locked() != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL2, 0x00U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL3, 0x02U) != ESP_OK ||
        apply_input_channel_locked() != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL5, ES8388_FSRATIO_256) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL6, 0x30U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL7, 0x20U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL8, 0x00U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL9, 0x00U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCCONTROL10, 0x00U) != ESP_OK ||
        write_codec_reg_locked(ES8388_REG_ADCPOWER, 0x00U) != ESP_OK) {
        return ESP_FAIL;
    }

    /* Release state machines onto live 256fs MCLK, settle, then apply output volume/unmute. */
    if (write_codec_reg_locked(ES8388_REG_CHIPPOWER, 0x00U) != ESP_OK) {
        return ESP_FAIL;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
    return apply_output_gain_locked();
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

    if (s_i2c_dev != NULL) {
        (void)i2c_master_bus_rm_device(s_i2c_dev);
        s_i2c_dev = NULL;
    }

    const uint32_t speed_hz = cfg->i2c_speed_hz > 0 ? cfg->i2c_speed_hz : ES8388_I2C_DEFAULT_HZ;
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = (uint16_t)(cfg->codec_i2c_addr_8bit >> 1),
        .scl_speed_hz = speed_hz,
    };
    esp_err_t err = i2c_master_bus_add_device(cfg->i2c_bus, &dev_cfg, &s_i2c_dev);
    if (err != ESP_OK) {
        return err;
    }

    /* Probe ES8388 via synchronous register read to leave I2C FSM clean on NACK. */
    uint8_t probe_reg = ES8388_REG_CONTROL1;
    uint8_t probe_val = 0x00;
    esp_err_t probe_err = ESP_ERR_NOT_FOUND;
    for (int attempt = 0; attempt < 2; ++attempt) {
        probe_err = i2c_master_transmit_receive(s_i2c_dev, &probe_reg, 1, &probe_val, 1,
                                                ES8388_I2C_TIMEOUT_MS);
        if (probe_err == ESP_OK) {
            break;
        }
        esp_rom_delay_us(ES8388_I2C_RETRY_US);
    }
    if (probe_err != ESP_OK) {
        (void)i2c_master_bus_rm_device(s_i2c_dev);
        s_i2c_dev = NULL;
        return ESP_ERR_NOT_FOUND;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(cfg->i2s_port, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = cfg->dma_desc_num;
    chan_cfg.dma_frame_num = cfg->dma_frame_num;
    chan_cfg.auto_clear = true;
    err = i2s_new_channel(&chan_cfg, &s_tx_chan, &s_rx_chan);
    if (err != ESP_OK) {
        return err;
    }

    /* Always clock 32-bit stereo Philips I2S slots (64 BCLK/LRCK) with 256fs MCLK (MCLK/BCLK = 4).
     * This matches ES8388's native 64fs SCLK + 256fs MCLK table and avoids 18.432 MHz fractional jitter. */
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(cfg->sample_rate_hz),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = cfg->pins,
    };
    std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;

    err = i2s_channel_init_std_mode(s_tx_chan, &std_cfg);
    if (err != ESP_OK) {
        return err;
    }
    err = i2s_channel_init_std_mode(s_rx_chan, &std_cfg);
    if (err != ESP_OK) {
        return err;
    }
    if (cfg->low_drive_strength) {
        apply_low_drive_strength(&cfg->pins);
    }

    err = i2s_channel_enable(s_tx_chan);
    if (err != ESP_OK) {
        return err;
    }
    err = i2s_channel_enable(s_rx_chan);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(2));

    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    s_sample_rate_hz = cfg->sample_rate_hz;
    s_bit_depth = cfg->bit_depth;
    s_in_gain_db = cfg->initial_in_gain_db > 24U ? 24U : cfg->initial_in_gain_db;
    s_analog_bypass = cfg->initial_bypass;
    s_out_mode = cfg->out_mode;
    s_in_ch = cfg->in_ch;
    s_volume_pct = (cfg->initial_volume_pct < 0) ? 0 : (cfg->initial_volume_pct > 100 ? 100 : cfg->initial_volume_pct);

    err = init_codec_registers_locked();
    if (err == ESP_OK) {
        s_dev_opened = true;
        ESP_LOGI(TAG, "ES8388 ready: %lu Hz, %u-bit PCM (32b/64fs I2S, 256fs MCLK), vol=%d%%, in=+%u dB",
                 (unsigned long)s_sample_rate_hz, s_bit_depth, s_volume_pct, s_in_gain_db);
    }
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

bool es8388_audio_is_open(void)
{
    return s_dev_opened && s_tx_chan != NULL && s_rx_chan != NULL;
}

esp_err_t es8388_audio_reconfigure(uint32_t sample_rate_hz, uint8_t bit_depth)
{
    if (!s_dev_opened || s_ctrl_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (sample_rate_hz == 0 || (bit_depth != 16 && bit_depth != 24)) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    if (sample_rate_hz == s_sample_rate_hz) {
        s_bit_depth = bit_depth;
        xSemaphoreGive(s_ctrl_mutex);
        return ESP_OK;
    }

    (void)write_codec_reg_locked(ES8388_REG_DACCONTROL3, 0x24U);
    (void)write_codec_reg_locked(ES8388_REG_DACPOWER, ES8388_DACPOWER_OFF);
    (void)write_codec_reg_locked(ES8388_REG_CHIPPOWER, 0xF3U);

    (void)i2s_channel_disable(s_rx_chan);
    (void)i2s_channel_disable(s_tx_chan);

    i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate_hz);
    clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    esp_err_t err = i2s_channel_reconfig_std_clock(s_tx_chan, &clk_cfg);
    if (err == ESP_OK) {
        err = i2s_channel_reconfig_std_clock(s_rx_chan, &clk_cfg);
    }
    (void)i2s_channel_enable(s_tx_chan);
    (void)i2s_channel_enable(s_rx_chan);
    vTaskDelay(pdMS_TO_TICKS(2));

    if (err == ESP_OK) {
        err = write_codec_reg_locked(ES8388_REG_CHIPPOWER, 0x00U);
        vTaskDelay(pdMS_TO_TICKS(3));
        if (err == ESP_OK) {
            err = apply_output_gain_locked();
        }
    }

    if (err == ESP_OK) {
        s_sample_rate_hz = sample_rate_hz;
        s_bit_depth = bit_depth;
        ESP_LOGI(TAG, "ES8388 clock updated: %lu Hz, %u-bit PCM (256fs MCLK)",
                 (unsigned long)s_sample_rate_hz, s_bit_depth);
    }
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

esp_err_t es8388_audio_read(void *buf, size_t len_bytes)
{
    if (!s_dev_opened || buf == NULL || len_bytes == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t sub = (s_bit_depth == 24U) ? 3U : 2U;
    if ((len_bytes % (2U * sub)) != 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t *dst = (uint8_t *)buf;
    size_t rem_samples = len_bytes / sub;
    while (rem_samples > 0) {
        const size_t chunk_samples = rem_samples > ES8388_MAX_IO_SAMPLES ? ES8388_MAX_IO_SAMPLES : rem_samples;
        const size_t i2s_bytes = chunk_samples * sizeof(int32_t);
        size_t bytes_read = 0;
        esp_err_t err = i2s_channel_read(s_rx_chan, s_rx_i2s_buf, i2s_bytes,
                                         &bytes_read, pdMS_TO_TICKS(ES8388_I2S_TIMEOUT_MS));
        if (err != ESP_OK || bytes_read != i2s_bytes) {
            return ESP_FAIL;
        }

        if (sub == 3U) {
            for (size_t i = 0; i < chunk_samples; ++i) {
                const uint32_t w = (uint32_t)s_rx_i2s_buf[i];
                dst[3U * i + 0U] = (uint8_t)((w >> 8) & 0xFFU);
                dst[3U * i + 1U] = (uint8_t)((w >> 16) & 0xFFU);
                dst[3U * i + 2U] = (uint8_t)((w >> 24) & 0xFFU);
            }
            dst += chunk_samples * 3U;
        } else {
            for (size_t i = 0; i < chunk_samples; ++i) {
                const int32_t s24 = s_rx_i2s_buf[i] >> 8;
                int32_t s16 = (s24 + 128) >> 8;
                if (s16 > 32767) {
                    s16 = 32767;
                } else if (s16 < -32768) {
                    s16 = -32768;
                }
                dst[2U * i + 0U] = (uint8_t)(s16 & 0xFF);
                dst[2U * i + 1U] = (uint8_t)((s16 >> 8) & 0xFF);
            }
            dst += chunk_samples * 2U;
        }
        rem_samples -= chunk_samples;
    }
    return ESP_OK;
}

esp_err_t es8388_audio_write(const void *buf, size_t len_bytes)
{
    if (!s_dev_opened || buf == NULL || len_bytes == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t sub = (s_bit_depth == 24U) ? 3U : 2U;
    if ((len_bytes % (2U * sub)) != 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t *src = (const uint8_t *)buf;
    size_t rem_samples = len_bytes / sub;
    while (rem_samples > 0) {
        const size_t chunk_samples = rem_samples > ES8388_MAX_IO_SAMPLES ? ES8388_MAX_IO_SAMPLES : rem_samples;
        if (sub == 3U) {
            for (size_t i = 0; i < chunk_samples; ++i) {
                const uint32_t u24 = (uint32_t)src[3U * i + 0U] |
                                     ((uint32_t)src[3U * i + 1U] << 8) |
                                     ((uint32_t)src[3U * i + 2U] << 16);
                s_tx_i2s_buf[i] = (int32_t)(u24 << 8);
            }
            src += chunk_samples * 3U;
        } else {
            for (size_t i = 0; i < chunk_samples; ++i) {
                const uint32_t u16 = (uint32_t)src[2U * i + 0U] |
                                     ((uint32_t)src[2U * i + 1U] << 8);
                s_tx_i2s_buf[i] = (int32_t)(u16 << 16);
            }
            src += chunk_samples * 2U;
        }

        const size_t i2s_bytes = chunk_samples * sizeof(int32_t);
        size_t bytes_written = 0;
        esp_err_t err = i2s_channel_write(s_tx_chan, s_tx_i2s_buf, i2s_bytes,
                                          &bytes_written, pdMS_TO_TICKS(ES8388_I2S_TIMEOUT_MS));
        if (err != ESP_OK || bytes_written != i2s_bytes) {
            return ESP_FAIL;
        }
        rem_samples -= chunk_samples;
    }
    return ESP_OK;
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
    ESP_LOGI(TAG, "Analog monitor bypass: %s", enabled ? "ENABLED" : "DISABLED");
    return err;
}

bool es8388_audio_get_analog_bypass(void)
{
    return s_analog_bypass;
}

esp_err_t es8388_audio_set_output_mode(es8388_out_mode_t mode)
{
    if ((int)mode < (int)ES8388_OUT_STEREO || (int)mode > (int)ES8388_OUT_MONO_INVR) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_ctrl_mutex == NULL || !s_dev_opened) {
        s_out_mode = mode;
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    s_out_mode = mode;
    const esp_err_t err = apply_output_mode_locked();
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

es8388_out_mode_t es8388_audio_get_output_mode(void)
{
    return s_out_mode;
}

esp_err_t es8388_audio_set_input_channel(es8388_in_ch_t ch)
{
    if ((int)ch < (int)ES8388_IN_STEREO || (int)ch > (int)ES8388_IN_SWAP_LR) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_ctrl_mutex == NULL || !s_dev_opened) {
        s_in_ch = ch;
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    s_in_ch = ch;
    const esp_err_t err = apply_input_channel_locked();
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

es8388_in_ch_t es8388_audio_get_input_channel(void)
{
    return s_in_ch;
}

esp_err_t es8388_audio_set_input_gain_db(uint8_t gain_db)
{
    if (gain_db > 24U) {
        gain_db = 24U;
    }
    if (s_ctrl_mutex == NULL || !s_dev_opened) {
        s_in_gain_db = gain_db;
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    s_in_gain_db = gain_db;
    const esp_err_t err = apply_input_gain_locked();
    xSemaphoreGive(s_ctrl_mutex);
    return err;
}

uint8_t es8388_audio_get_input_gain_db(void)
{
    return s_in_gain_db;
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
