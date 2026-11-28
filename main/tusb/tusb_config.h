#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/*--------------------------------------------------------------------
 * Common TinyUSB Configuration (ESP32-S3 Full-Speed USB OTG Device)
 *--------------------------------------------------------------------*/
#ifndef CFG_TUSB_MCU
#define CFG_TUSB_MCU OPT_MCU_ESP32S3
#endif

#define CFG_TUSB_OS          OPT_OS_FREERTOS
#define CFG_TUSB_OS_INC_PATH freertos/
#define CFG_TUSB_DEBUG       0

/* DWC2 Buffer DMA + Periodic Transfer Interrupt for Isochronous Audio */
#define CFG_TUD_ENABLED           1
#define CFG_TUSB_RHPORT0_MODE     (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUD_DWC2_DMA_ENABLE   1
#define CFG_TUD_DWC2_SLAVE_ENABLE 0
#define CFG_TUD_DWC2_PTI_ENABLE   1

#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN TU_ATTR_ALIGNED(4)

#define CFG_TUD_ENDPOINT0_SIZE 64

/*--------------------------------------------------------------------
 * Dual UAC 1.0 / UAC 2.0 Device Class Configuration (non-audio classes OFF)
 *--------------------------------------------------------------------*/
#define CFG_TUD_AUDIO  1
#define CFG_TUD_CDC    0
#define CFG_TUD_MSC    0
#define CFG_TUD_HID    0
#define CFG_TUD_MIDI   0
#define CFG_TUD_VENDOR 0

/* Max packet size at 48 kHz stereo 24-bit (3 B/sample) with +1 frame margin:
 * (48 + 1) * 2 * 3 = 294 bytes. */
#define CFG_TUD_AUDIO_ENABLE_EP_IN               1
#define CFG_TUD_AUDIO_ENABLE_EP_OUT              1
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP         0
#define CFG_TUD_AUDIO_ENABLE_INTERRUPT_EP        0
#define CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL         1
/* 128 B holds UAC 2.0 4-subrange Clock Source RANGE responses (2 + 4 * 12 = 50 B) with margin. */
#define CFG_TUD_AUDIO_CTRL_BUF_SZ                128
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX        294
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX       294

/* 4320 bytes = 720 * 6 (24-bit stereo) = 1080 * 4 (16-bit stereo), ~15 ms @ 48 kHz 24-bit.
 * Half-depth threshold (2160 B) is also an exact integer multiple of both 4 and 6 bytes. */
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ     4320
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ    4320

#ifdef __cplusplus
}
#endif
