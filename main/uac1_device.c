#include "uac1_device.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "es8388_audio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_private/usb_phy.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "tusb.h"
#include "uac1_descriptors.h"

static const char *TAG = "uac1_device";

#define UAC1_VID 0x303A
#define UAC1_PID 0x4010

/* UAC 1.0 Feature Unit volume range in 1/256 dB units (-45.0 dB .. 0.0 dB, 1.0 dB step) */
#define UAC1_VOL_MIN_DB256 (-45 * 256)
#define UAC1_VOL_MAX_DB256 (0)
#define UAC1_VOL_RES_DB256 (256)

/* Half of 4320 B software FIFO; divisible by both 4 (16-bit stereo) and 6 (24-bit stereo). */
#define UAC1_EP_IN_PREFILL_BYTES 2160U

#define TUSB_TASK_PRIO    21
#define AUDIO_STREAM_PRIO 19
#define AUDIO_CORE_ID     0

static usb_phy_handle_t s_phy_hdl = NULL;
static SemaphoreHandle_t s_reconfig_mutex = NULL;

static uint32_t s_active_rate_hz = 48000;
static uint8_t s_active_bits = 16;
static uint8_t s_active_subframe_bytes = 2;

static bool s_fu_mute[3] = {false, false, false};
static int16_t s_fu_vol_db256[3] = {0, 0, 0};

static atomic_bool s_spk_streaming = false;
static atomic_bool s_mic_streaming = false;
static atomic_bool s_reconfiguring = false;
static atomic_bool s_spk_parked = true;
static atomic_bool s_mic_parked = true;
static atomic_bool s_spk_primed = false;

static tusb_desc_device_t s_desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = 0x00,
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = UAC1_VID,
    .idProduct = UAC1_PID,
    .bcdDevice = 0x0100,
    .iManufacturer = UAC1_STRID_MANUFACTURER,
    .iProduct = UAC1_STRID_PRODUCT,
    .iSerialNumber = UAC1_STRID_SERIAL,
    .bNumConfigurations = 0x01,
};

static uint8_t s_desc_cfg[UAC1_CONFIG_TOTAL_LEN];
static uint8_t s_zero_prefill[UAC1_EP_IN_PREFILL_BYTES];
static char s_serial_str[16] = "CORES3UAC1";
static char s_product_str[32] = "CoreS3 UAC1 Audio Link";
static uint16_t s_desc_str[32];

static uint8_t rate_to_index(uint32_t rate_hz)
{
    switch (rate_hz) {
    case 16000:
        return 0;
    case 32000:
        return 1;
    case 44100:
        return 2;
    case 48000:
    default:
        return 3;
    }
}

static int16_t pct_to_db256(int pct)
{
    if (pct <= 0) {
        return UAC1_VOL_MIN_DB256;
    }
    if (pct >= 100) {
        return UAC1_VOL_MAX_DB256;
    }
    return (int16_t)(UAC1_VOL_MIN_DB256 +
                     ((pct * (UAC1_VOL_MAX_DB256 - UAC1_VOL_MIN_DB256)) / 100));
}

static int db256_to_pct(int16_t db256)
{
    if (db256 <= UAC1_VOL_MIN_DB256) {
        return 0;
    }
    if (db256 >= UAC1_VOL_MAX_DB256) {
        return 100;
    }
    return (int)(((int32_t)(db256 - UAC1_VOL_MIN_DB256) * 100) /
                 (UAC1_VOL_MAX_DB256 - UAC1_VOL_MIN_DB256));
}

static void update_usb_app_state(void)
{
    const bool spk = atomic_load(&s_spk_streaming);
    const bool mic = atomic_load(&s_mic_streaming);
    usb_link_state_t st = USB_LINK_DETACHED;
    if (tud_mounted()) {
        st = (spk || mic) ? USB_LINK_STREAMING : USB_LINK_MOUNTED;
    }
    app_config_set_usb_state(st, spk, mic);
}

static void rebuild_runtime_descriptors(uint32_t sample_rate_hz, uint8_t bit_depth)
{
    const uint8_t subframe_bytes = (bit_depth == 24) ? 3U : 2U;
    const uint16_t ep_max_sz = (uint16_t)TUD_AUDIO_EP_SIZE(false, sample_rate_hz, subframe_bytes, 2);

    const uint8_t tmpl[] = {
        UAC1_PURE_STEREO_CONFIG_DESCRIPTOR(sample_rate_hz, subframe_bytes, bit_depth, ep_max_sz),
    };
    _Static_assert(sizeof(tmpl) == UAC1_CONFIG_TOTAL_LEN, "UAC 1.0 descriptor length mismatch");
    memcpy(s_desc_cfg, tmpl, sizeof(s_desc_cfg));

    s_active_rate_hz = sample_rate_hz;
    s_active_bits = bit_depth;
    s_active_subframe_bytes = subframe_bytes;

    /* Encode format index into bcdDevice so host OS drivers (Windows usbaudio.sys / macOS)
     * never serve stale cached endpoint descriptors after soft re-enumeration. */
    const uint16_t rev_code =
        (uint16_t)(0x0100U | ((bit_depth == 24 ? 1U : 0U) << 4U) | (rate_to_index(sample_rate_hz) & 0x0FU));
    s_desc_device.bcdDevice = rev_code;

    snprintf(s_product_str, sizeof(s_product_str), "CoreS3 UAC1 %luk/%ub",
             (unsigned long)(sample_rate_hz / 1000U), bit_depth);
}

/*--------------------------------------------------------------------
 * TinyUSB Standard Descriptor Callbacks
 *--------------------------------------------------------------------*/
uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&s_desc_device;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return s_desc_cfg;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    uint8_t chr_count = 0;

    if (index == UAC1_STRID_LANGID) {
        s_desc_str[1] = 0x0409;
        chr_count = 1;
    } else {
        const char *str = NULL;
        switch (index) {
        case UAC1_STRID_MANUFACTURER:
            str = "Espressif / M5Stack";
            break;
        case UAC1_STRID_PRODUCT:
            str = s_product_str;
            break;
        case UAC1_STRID_SERIAL:
            str = s_serial_str;
            break;
        case UAC1_STRID_AC_INTERFACE:
            str = "ESP Audio Link UAC1";
            break;
        case UAC1_STRID_SPK_INTERFACE:
            str = "ESP Audio Link Playback";
            break;
        case UAC1_STRID_MIC_INTERFACE:
            str = "ESP Audio Link Capture";
            break;
        default:
            return NULL;
        }
        size_t len = strlen(str);
        if (len > 31) {
            len = 31;
        }
        chr_count = (uint8_t)len;
        for (uint8_t i = 0; i < chr_count; ++i) {
            s_desc_str[1 + i] = (uint16_t)str[i];
        }
    }

    s_desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2U * chr_count + 2U));
    return s_desc_str;
}

/*--------------------------------------------------------------------
 * TinyUSB Lifecycle & UAC 1.0 Class Callbacks
 *--------------------------------------------------------------------*/
void tud_mount_cb(void)
{
    atomic_store(&s_spk_streaming, false);
    atomic_store(&s_mic_streaming, false);
    atomic_store(&s_spk_primed, false);
    app_config_set_usb_state(USB_LINK_MOUNTED, false, false);
    ESP_LOGI(TAG, "USB mounted (%lu Hz, %u-bit)", (unsigned long)s_active_rate_hz, s_active_bits);
}

void tud_umount_cb(void)
{
    atomic_store(&s_spk_streaming, false);
    atomic_store(&s_mic_streaming, false);
    atomic_store(&s_spk_primed, false);
    app_config_set_usb_state(USB_LINK_DETACHED, false, false);
    ESP_LOGI(TAG, "USB unmounted");
}

void tud_suspend_cb(bool remote_wakeup_en)
{
    (void)remote_wakeup_en;
    atomic_store(&s_spk_streaming, false);
    atomic_store(&s_mic_streaming, false);
    atomic_store(&s_spk_primed, false);
    app_config_set_usb_state(USB_LINK_SUSPENDED, false, false);
}

void tud_resume_cb(void)
{
    update_usb_app_state();
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    const uint8_t itf = tu_u16_low(tu_le16toh(p_request->wIndex));
    if (itf == UAC1_ITF_NUM_AS_SPK) {
        atomic_store(&s_spk_streaming, false);
        atomic_store(&s_spk_primed, false);
        tud_audio_clear_ep_out_ff();
    } else if (itf == UAC1_ITF_NUM_AS_MIC) {
        atomic_store(&s_mic_streaming, false);
        tud_audio_clear_ep_in_ff();
    }
    update_usb_app_state();
    return true;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    const uint8_t itf = tu_u16_low(tu_le16toh(p_request->wIndex));
    const uint8_t alt = tu_u16_low(tu_le16toh(p_request->wValue));

    if (itf == UAC1_ITF_NUM_AS_SPK) {
        tud_audio_clear_ep_out_ff();
        atomic_store(&s_spk_primed, false);
        atomic_store(&s_spk_streaming, alt != 0U);
        ESP_LOGI(TAG, "Speaker stream %s", alt ? "START" : "STOP");
    } else if (itf == UAC1_ITF_NUM_AS_MIC) {
        tud_audio_clear_ep_in_ff();
        if (alt != 0U) {
            /* Prefill EP-IN FIFO to exact frame-aligned midpoint so flow-control sends
             * nominal packet sizes immediately on the first SOF without underrun. */
            tud_audio_set_ep_in_fifo_threshold(UAC1_EP_IN_PREFILL_BYTES);
            (void)tud_audio_write(s_zero_prefill, UAC1_EP_IN_PREFILL_BYTES);
        }
        atomic_store(&s_mic_streaming, alt != 0U);
        ESP_LOGI(TAG, "Microphone stream %s", alt ? "START" : "STOP");
    }
    update_usb_app_state();
    return true;
}

bool tud_audio_set_req_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;
    const uint8_t ctrl_sel = TU_U16_HIGH(p_request->wValue);
    if (ctrl_sel == AUDIO10_EP_CTRL_SAMPLING_FREQ &&
        p_request->bRequest == AUDIO10_CS_REQ_SET_CUR &&
        p_request->wLength == 3) {
        const uint32_t req_hz =
            (uint32_t)pBuff[0] | ((uint32_t)pBuff[1] << 8) | ((uint32_t)pBuff[2] << 16);
        if (req_hz == s_active_rate_hz) {
            return true;
        }
        ESP_LOGW(TAG, "Host requested unsupported rate %lu Hz (active %lu Hz)",
                 (unsigned long)req_hz, (unsigned long)s_active_rate_hz);
        return false;
    }
    return false;
}

bool tud_audio_get_req_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    const uint8_t ctrl_sel = TU_U16_HIGH(p_request->wValue);
    if (ctrl_sel == AUDIO10_EP_CTRL_SAMPLING_FREQ &&
        p_request->bRequest == AUDIO10_CS_REQ_GET_CUR) {
        uint8_t freq[3] = {
            (uint8_t)(s_active_rate_hz & 0xFFU),
            (uint8_t)((s_active_rate_hz >> 8) & 0xFFU),
            (uint8_t)((s_active_rate_hz >> 16) & 0xFFU),
        };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, freq, sizeof(freq));
    }
    return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;
    const uint8_t ch = TU_U16_LOW(p_request->wValue);
    const uint8_t ctrl_sel = TU_U16_HIGH(p_request->wValue);
    const uint8_t entity_id = TU_U16_HIGH(p_request->wIndex);

    if (entity_id != UAC1_ENTITY_SPK_FEATURE_UNIT || ch > 2) {
        return false;
    }

    if (ctrl_sel == AUDIO10_FU_CTRL_MUTE && p_request->bRequest == AUDIO10_CS_REQ_SET_CUR &&
        p_request->wLength == 1) {
        const bool muted = (pBuff[0] != 0U);
        s_fu_mute[ch] = muted;
        const bool eff_mute = s_fu_mute[0] || (s_fu_mute[1] && s_fu_mute[2]);
        (void)es8388_audio_set_mute(eff_mute);
        app_config_set_mute(eff_mute);
        return true;
    }

    if (ctrl_sel == AUDIO10_FU_CTRL_VOLUME && p_request->bRequest == AUDIO10_CS_REQ_SET_CUR &&
        p_request->wLength == 2) {
        const int16_t vol_db256 = (int16_t)((uint16_t)pBuff[0] | ((uint16_t)pBuff[1] << 8));
        s_fu_vol_db256[ch] = vol_db256;
        if (ch == 0 || ch == 1) {
            const int pct = db256_to_pct(vol_db256);
            (void)es8388_audio_set_volume(pct);
            app_config_set_volume(pct);
        }
        return true;
    }

    return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    const uint8_t ch = TU_U16_LOW(p_request->wValue);
    const uint8_t ctrl_sel = TU_U16_HIGH(p_request->wValue);
    const uint8_t entity_id = TU_U16_HIGH(p_request->wIndex);

    if (entity_id != UAC1_ENTITY_SPK_FEATURE_UNIT || ch > 2) {
        return false;
    }

    if (ctrl_sel == AUDIO10_FU_CTRL_MUTE && p_request->bRequest == AUDIO10_CS_REQ_GET_CUR) {
        uint8_t mute_val = s_fu_mute[ch] ? 1U : 0U;
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &mute_val, sizeof(mute_val));
    }

    if (ctrl_sel == AUDIO10_FU_CTRL_VOLUME) {
        int16_t reply = 0;
        switch (p_request->bRequest) {
        case AUDIO10_CS_REQ_GET_CUR:
            reply = s_fu_vol_db256[ch];
            break;
        case AUDIO10_CS_REQ_GET_MIN:
            reply = UAC1_VOL_MIN_DB256;
            break;
        case AUDIO10_CS_REQ_GET_MAX:
            reply = UAC1_VOL_MAX_DB256;
            break;
        case AUDIO10_CS_REQ_GET_RES:
            reply = UAC1_VOL_RES_DB256;
            break;
        default:
            return false;
        }
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &reply, sizeof(reply));
    }

    return false;
}

bool tud_audio_set_req_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;
    (void)p_request;
    (void)pBuff;
    return false;
}

bool tud_audio_get_req_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    (void)p_request;
    return false;
}

/*--------------------------------------------------------------------
 * Real-Time Core 0 USB <-> I2S Tasks
 *--------------------------------------------------------------------*/
static void tusb_device_task(void *arg)
{
    (void)arg;
    for (;;) {
        tud_task();
    }
}

static void uac_spk_task(void *arg)
{
    (void)arg;
    /* Max 96 stereo frames * 6 B = 576 B in internal SRAM */
    uint8_t tx_buf[576];

    for (;;) {
        if (atomic_load(&s_reconfiguring) || !atomic_load(&s_spk_streaming) || !app_config_is_codec_ready()) {
            atomic_store(&s_spk_parked, true);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        atomic_store(&s_spk_parked, false);

        const uint16_t frame_bytes = (uint16_t)(2U * s_active_subframe_bytes);
        const uint16_t frames_1ms = (uint16_t)((s_active_rate_hz + 999U) / 1000U);
        const uint16_t prime_bytes = (uint16_t)(4U * frames_1ms * frame_bytes);
        const uint16_t high_water_bytes = (uint16_t)(11U * frames_1ms * frame_bytes);
        const uint16_t chunk_bytes = (uint16_t)(2U * frames_1ms * frame_bytes);

        const uint16_t avail = tud_audio_available();
        if (!atomic_load(&s_spk_primed)) {
            if (avail < prime_bytes) {
                vTaskDelay(pdMS_TO_TICKS(1));
                continue;
            }
            atomic_store(&s_spk_primed, true);
        }

        if (avail < frame_bytes) {
            /* Stream starved briefly; re-prime smoothly on next host burst. */
            atomic_store(&s_spk_primed, false);
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        /* Bound positive clock drift by discarding one stereo frame if FIFO exceeds ~11 ms. */
        if (avail > high_water_bytes) {
            uint8_t discard[6];
            (void)tud_audio_read(discard, frame_bytes);
        }

        uint16_t to_read = avail < chunk_bytes ? avail : chunk_bytes;
        if (to_read > sizeof(tx_buf)) {
            to_read = sizeof(tx_buf);
        }
        to_read = (uint16_t)((to_read / frame_bytes) * frame_bytes);
        if (to_read == 0) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }

        const uint16_t got = tud_audio_read(tx_buf, to_read);
        const uint16_t aligned_got = (uint16_t)((got / frame_bytes) * frame_bytes);
        if (aligned_got > 0) {
            (void)es8388_audio_write(tx_buf, aligned_got);
        }
    }
}

static void uac_mic_task(void *arg)
{
    (void)arg;
    /* 48 stereo frames * 6 B = 288 B max per I2S DMA read */
    uint8_t rx_buf[288];

    for (;;) {
        if (atomic_load(&s_reconfiguring) || !atomic_load(&s_mic_streaming) || !app_config_is_codec_ready()) {
            atomic_store(&s_mic_parked, true);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        atomic_store(&s_mic_parked, false);

        const size_t frame_bytes = (size_t)(2U * s_active_subframe_bytes);
        const size_t read_bytes = 48U * frame_bytes;
        if (es8388_audio_read(rx_buf, read_bytes) == ESP_OK) {
            if (atomic_load(&s_mic_streaming) && !atomic_load(&s_reconfiguring)) {
                (void)tud_audio_write(rx_buf, (uint16_t)read_bytes);
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

/*--------------------------------------------------------------------
 * Public Control API
 *--------------------------------------------------------------------*/
esp_err_t uac1_device_init(uint32_t sample_rate_hz, uint8_t bit_depth, int initial_volume_pct)
{
    if (s_reconfig_mutex == NULL) {
        s_reconfig_mutex = xSemaphoreCreateMutex();
        if (s_reconfig_mutex == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    uint8_t mac[6] = {0};
    if (esp_efuse_mac_get_default(mac) == ESP_OK) {
        snprintf(s_serial_str, sizeof(s_serial_str), "%02X%02X%02X%02X%02X%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }

    uac1_device_sync_volume_from_ui(initial_volume_pct);
    rebuild_runtime_descriptors(sample_rate_hz, bit_depth);

    const usb_phy_config_t phy_conf = {
        .controller = USB_PHY_CTRL_OTG,
        .target = USB_PHY_TARGET_INT,
        .otg_mode = USB_OTG_MODE_DEVICE,
        .otg_speed = USB_PHY_SPEED_FULL,
    };
    ESP_RETURN_ON_ERROR(usb_new_phy(&phy_conf, &s_phy_hdl), TAG, "usb_new_phy failed");

    if (!tusb_init()) {
        ESP_LOGE(TAG, "tusb_init failed");
        return ESP_FAIL;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(tusb_device_task, "tusb_dev", 4096, NULL,
                                            TUSB_TASK_PRIO, NULL, AUDIO_CORE_ID);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "create tusb_dev failed");

    ok = xTaskCreatePinnedToCore(uac_spk_task, "uac_spk", 4096, NULL,
                                 AUDIO_STREAM_PRIO, NULL, AUDIO_CORE_ID);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "create uac_spk failed");

    ok = xTaskCreatePinnedToCore(uac_mic_task, "uac_mic", 4096, NULL,
                                 AUDIO_STREAM_PRIO, NULL, AUDIO_CORE_ID);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "create uac_mic failed");

    ESP_LOGI(TAG, "Pure UAC 1.0 device started: %lu Hz, %u-bit stereo (SN %s)",
             (unsigned long)sample_rate_hz, bit_depth, s_serial_str);
    return ESP_OK;
}

esp_err_t uac1_device_apply_protocol(uint32_t sample_rate_hz, uint8_t bit_depth)
{
    if (!app_config_is_valid_rate(sample_rate_hz) || !app_config_is_valid_bits(bit_depth)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_reconfig_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_reconfig_mutex, portMAX_DELAY);

    if (sample_rate_hz == s_active_rate_hz && bit_depth == s_active_bits) {
        xSemaphoreGive(s_reconfig_mutex);
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Re-enumerating UAC 1.0 -> %lu Hz, %u-bit...",
             (unsigned long)sample_rate_hz, bit_depth);

    /* 1. Pause streaming workers and wait until both park outside I2S DMA calls. */
    atomic_store(&s_reconfiguring, true);
    atomic_store(&s_spk_streaming, false);
    atomic_store(&s_mic_streaming, false);
    atomic_store(&s_spk_primed, false);

    for (int wait_ms = 0; wait_ms < 100; ++wait_ms) {
        if (atomic_load(&s_spk_parked) && atomic_load(&s_mic_parked)) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    /* 2. Soft-detach D+ pull-up so USB host tears down previous audio device cleanly. */
    tud_disconnect();
    app_config_set_usb_state(USB_LINK_DETACHED, false, false);
    tud_audio_clear_ep_out_ff();
    tud_audio_clear_ep_in_ff();

    /* 3. Reconfigure ES8388 & I2S0 clocks/slot width and rebuild UAC 1.0 descriptors. */
    esp_err_t codec_err = ESP_OK;
    if (app_config_is_codec_ready()) {
        codec_err = es8388_audio_reconfigure(sample_rate_hz, bit_depth);
    }
    rebuild_runtime_descriptors(sample_rate_hz, bit_depth);
    app_config_set_protocol(sample_rate_hz, bit_depth);

    /* Hold USB bus detached for 250 ms so every host controller sees a clean disconnect. */
    vTaskDelay(pdMS_TO_TICKS(250));

    atomic_store(&s_reconfiguring, false);
    tud_connect();

    xSemaphoreGive(s_reconfig_mutex);
    return codec_err;
}

void uac1_device_sync_volume_from_ui(int volume_pct)
{
    const int16_t db256 = pct_to_db256(volume_pct);
    s_fu_vol_db256[0] = db256;
    s_fu_vol_db256[1] = db256;
    s_fu_vol_db256[2] = db256;
}

void uac1_device_sync_mute_from_ui(bool muted)
{
    s_fu_mute[0] = muted;
    s_fu_mute[1] = muted;
    s_fu_mute[2] = muted;
}
