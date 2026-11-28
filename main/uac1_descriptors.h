#pragma once

#include "tusb.h"

/*--------------------------------------------------------------------
 * Pure USB Audio Class 1.0 Full-Duplex Stereo Descriptor Layout
 *
 * Interface 0: AudioControl (bcdADC = 0x0100)
 *   - 0x01: Speaker Input Terminal  (USB Streaming, 2ch L+R)
 *   - 0x02: Speaker Feature Unit    (Master + Ch1 + Ch2 Mute & Volume)
 *   - 0x03: Speaker Output Terminal (Headphones, src = 0x02)
 *   - 0x11: Mic Input Terminal      (Generic Mic/Line, 2ch L+R)
 *   - 0x13: Mic Output Terminal     (USB Streaming, src = 0x11)
 * Interface 1: Speaker AudioStreaming (Alt 0 idle, Alt 1 Adaptive ISO OUT 0x01)
 * Interface 2: Microphone AudioStreaming (Alt 0 idle, Alt 1 Async ISO IN 0x81)
 *--------------------------------------------------------------------*/

enum {
    UAC1_ITF_NUM_AC = 0,
    UAC1_ITF_NUM_AS_SPK,
    UAC1_ITF_NUM_AS_MIC,
    UAC1_ITF_NUM_TOTAL
};

#define UAC1_EP_SPK_OUT 0x01
#define UAC1_EP_MIC_IN  0x81

#define UAC1_ENTITY_SPK_INPUT_TERMINAL  0x01
#define UAC1_ENTITY_SPK_FEATURE_UNIT    0x02
#define UAC1_ENTITY_SPK_OUTPUT_TERMINAL 0x03
#define UAC2_ENTITY_CLOCK_SOURCE        0x10
#define UAC1_ENTITY_MIC_INPUT_TERMINAL  0x11
#define UAC1_ENTITY_MIC_OUTPUT_TERMINAL 0x13

enum {
    UAC1_STRID_LANGID = 0,
    UAC1_STRID_MANUFACTURER,
    UAC1_STRID_PRODUCT,
    UAC1_STRID_SERIAL,
    UAC1_STRID_AC_INTERFACE,
    UAC1_STRID_SPK_INTERFACE,
    UAC1_STRID_MIC_INTERFACE,
    UAC2_STRID_CLOCK_SOURCE,
};

#define UAC1_CHANNEL_CFG_STEREO (AUDIO10_CHANNEL_CONFIG_LEFT_FRONT | AUDIO10_CHANNEL_CONFIG_RIGHT_FRONT)
#define UAC1_FU_CTRL_BITMAP     (AUDIO10_FU_CONTROL_BM_MUTE | AUDIO10_FU_CONTROL_BM_VOLUME)

#define UAC1_CS_AC_UNITS_LEN ( \
    TUD_AUDIO10_DESC_INPUT_TERM_LEN + \
    TUD_AUDIO10_DESC_FEATURE_UNIT_LEN(2) + \
    TUD_AUDIO10_DESC_OUTPUT_TERM_LEN + \
    TUD_AUDIO10_DESC_INPUT_TERM_LEN + \
    TUD_AUDIO10_DESC_OUTPUT_TERM_LEN)

#define UAC1_AUDIO_FUNC_DESC_LEN ( \
    TUD_AUDIO10_DESC_STD_AC_LEN + \
    TUD_AUDIO10_DESC_CS_AC_LEN(2) + \
    UAC1_CS_AC_UNITS_LEN + \
    /* Speaker AS Alt 0 + Alt 1 */ \
    TUD_AUDIO10_DESC_STD_AS_LEN + \
    TUD_AUDIO10_DESC_STD_AS_LEN + \
    TUD_AUDIO10_DESC_CS_AS_INT_LEN + \
    TUD_AUDIO10_DESC_TYPE_I_FORMAT_LEN(1) + \
    TUD_AUDIO10_DESC_STD_AS_ISO_EP_LEN + \
    TUD_AUDIO10_DESC_CS_AS_ISO_EP_LEN + \
    /* Microphone AS Alt 0 + Alt 1 */ \
    TUD_AUDIO10_DESC_STD_AS_LEN + \
    TUD_AUDIO10_DESC_STD_AS_LEN + \
    TUD_AUDIO10_DESC_CS_AS_INT_LEN + \
    TUD_AUDIO10_DESC_TYPE_I_FORMAT_LEN(1) + \
    TUD_AUDIO10_DESC_STD_AS_ISO_EP_LEN + \
    TUD_AUDIO10_DESC_CS_AS_ISO_EP_LEN)

#define UAC1_CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + UAC1_AUDIO_FUNC_DESC_LEN)

#define UAC1_PURE_STEREO_CONFIG_DESCRIPTOR(_sample_rate, _subframe_bytes, _bit_res, _ep_max_sz) \
    TUD_CONFIG_DESCRIPTOR(1, UAC1_ITF_NUM_TOTAL, 0, UAC1_CONFIG_TOTAL_LEN, 0x00, 100), \
    /* Interface 0: Standard AC */ \
    TUD_AUDIO10_DESC_STD_AC(UAC1_ITF_NUM_AC, 0x00, UAC1_STRID_AC_INTERFACE), \
    /* Class-Specific AC Header (bcdADC = 0x0100, collection = AS_SPK, AS_MIC) */ \
    TUD_AUDIO10_DESC_CS_AC(0x0100, UAC1_CS_AC_UNITS_LEN, UAC1_ITF_NUM_AS_SPK, UAC1_ITF_NUM_AS_MIC), \
    /* Speaker Terminals & Feature Unit */ \
    TUD_AUDIO10_DESC_INPUT_TERM(UAC1_ENTITY_SPK_INPUT_TERMINAL, AUDIO_TERM_TYPE_USB_STREAMING, \
                                UAC1_ENTITY_MIC_OUTPUT_TERMINAL, 2, UAC1_CHANNEL_CFG_STEREO, 0x00, 0x00), \
    TUD_AUDIO10_DESC_FEATURE_UNIT(UAC1_ENTITY_SPK_FEATURE_UNIT, UAC1_ENTITY_SPK_INPUT_TERMINAL, 0x00, \
                                  UAC1_FU_CTRL_BITMAP, UAC1_FU_CTRL_BITMAP, UAC1_FU_CTRL_BITMAP), \
    TUD_AUDIO10_DESC_OUTPUT_TERM(UAC1_ENTITY_SPK_OUTPUT_TERMINAL, AUDIO_TERM_TYPE_OUT_HEADPHONES, \
                                 0x00, UAC1_ENTITY_SPK_FEATURE_UNIT, 0x00), \
    /* Microphone Terminals */ \
    TUD_AUDIO10_DESC_INPUT_TERM(UAC1_ENTITY_MIC_INPUT_TERMINAL, AUDIO_TERM_TYPE_IN_GENERIC_MIC, \
                                0x00, 2, UAC1_CHANNEL_CFG_STEREO, 0x00, 0x00), \
    TUD_AUDIO10_DESC_OUTPUT_TERM(UAC1_ENTITY_MIC_OUTPUT_TERMINAL, AUDIO_TERM_TYPE_USB_STREAMING, \
                                 UAC1_ENTITY_SPK_INPUT_TERMINAL, UAC1_ENTITY_MIC_INPUT_TERMINAL, 0x00), \
    /* Interface 1: Speaker AS Alt 0 (idle) & Alt 1 (active) */ \
    TUD_AUDIO10_DESC_STD_AS_INT(UAC1_ITF_NUM_AS_SPK, 0x00, 0x00, UAC1_STRID_SPK_INTERFACE), \
    TUD_AUDIO10_DESC_STD_AS_INT(UAC1_ITF_NUM_AS_SPK, 0x01, 0x01, UAC1_STRID_SPK_INTERFACE), \
    TUD_AUDIO10_DESC_CS_AS_INT(UAC1_ENTITY_SPK_INPUT_TERMINAL, 0x01, AUDIO10_DATA_FORMAT_TYPE_I_PCM), \
    TUD_AUDIO10_DESC_TYPE_I_FORMAT(2, _subframe_bytes, _bit_res, _sample_rate), \
    TUD_AUDIO10_DESC_STD_AS_ISO_EP(UAC1_EP_SPK_OUT, \
                                   (uint8_t)(TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ADAPTIVE), \
                                   _ep_max_sz, 0x01, 0x00), \
    TUD_AUDIO10_DESC_CS_AS_ISO_EP(AUDIO10_CS_AS_ISO_DATA_EP_ATT_SAMPLING_FRQ, \
                                  AUDIO10_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC, 0x0001), \
    /* Interface 2: Microphone AS Alt 0 (idle) & Alt 1 (active) */ \
    TUD_AUDIO10_DESC_STD_AS_INT(UAC1_ITF_NUM_AS_MIC, 0x00, 0x00, UAC1_STRID_MIC_INTERFACE), \
    TUD_AUDIO10_DESC_STD_AS_INT(UAC1_ITF_NUM_AS_MIC, 0x01, 0x01, UAC1_STRID_MIC_INTERFACE), \
    TUD_AUDIO10_DESC_CS_AS_INT(UAC1_ENTITY_MIC_OUTPUT_TERMINAL, 0x01, AUDIO10_DATA_FORMAT_TYPE_I_PCM), \
    TUD_AUDIO10_DESC_TYPE_I_FORMAT(2, _subframe_bytes, _bit_res, _sample_rate), \
    TUD_AUDIO10_DESC_STD_AS_ISO_EP(UAC1_EP_MIC_IN, \
                                   (uint8_t)(TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ASYNCHRONOUS), \
                                   _ep_max_sz, 0x01, 0x00), \
    TUD_AUDIO10_DESC_CS_AS_ISO_EP(AUDIO10_CS_AS_ISO_DATA_EP_ATT_SAMPLING_FRQ, \
                                  AUDIO10_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC, 0x0001)

/*--------------------------------------------------------------------
 * Pure USB Audio Class 2.0 Full-Duplex Stereo Descriptor Layout
 *
 * IAD (3 interfaces, AUDIO_FUNC_PROTOCOL_CODE_V2):
 * Interface 0: AudioControl (bcdADC = 0x0200, IO_BOX)
 *   - 0x10: Clock Source            (Internal Programmable Clock, SAM_FREQ RW, CLK_VALID R)
 *   - 0x01: Speaker Input Terminal  (USB Streaming, 2ch L+R, clk = 0x10)
 *   - 0x02: Speaker Feature Unit    (Master + Ch1 + Ch2 Mute & Volume RW)
 *   - 0x03: Speaker Output Terminal (Headphones, src = 0x02, clk = 0x10)
 *   - 0x11: Mic Input Terminal      (Generic Mic/Line, 2ch L+R, clk = 0x10)
 *   - 0x13: Mic Output Terminal     (USB Streaming, src = 0x11, clk = 0x10)
 * Interface 1: Speaker AudioStreaming
 *   - Alt 0: Idle (0 EPs)
 *   - Alt 1: 16-bit / 2B Stereo, Adaptive ISO OUT 0x01 (max 196 B)
 *   - Alt 2: 24-bit / 3B Stereo, Adaptive ISO OUT 0x01 (max 294 B)
 * Interface 2: Microphone AudioStreaming
 *   - Alt 0: Idle (0 EPs)
 *   - Alt 1: 16-bit / 2B Stereo, Asynchronous ISO IN 0x81 (max 196 B)
 *   - Alt 2: 24-bit / 3B Stereo, Asynchronous ISO IN 0x81 (max 294 B)
 *--------------------------------------------------------------------*/

#define UAC2_CHANNEL_CFG_STEREO (AUDIO20_CHANNEL_CONFIG_FRONT_LEFT | AUDIO20_CHANNEL_CONFIG_FRONT_RIGHT)
#define UAC2_FU_CTRL_RW         ((AUDIO20_CTRL_RW << AUDIO20_FEATURE_UNIT_CTRL_MUTE_POS) | \
                                 (AUDIO20_CTRL_RW << AUDIO20_FEATURE_UNIT_CTRL_VOLUME_POS))
#define UAC2_CLK_CTRL_MASK      ((AUDIO20_CTRL_RW << AUDIO20_CLOCK_SOURCE_CTRL_CLK_FRQ_POS) | \
                                 (AUDIO20_CTRL_R << AUDIO20_CLOCK_SOURCE_CTRL_CLK_VAL_POS))

#define UAC2_EP_MAX_16B 196U /* (48 + 1) * 2 * 2 */
#define UAC2_EP_MAX_24B 294U /* (48 + 1) * 2 * 3 */

#define UAC2_CS_AC_UNITS_LEN ( \
    TUD_AUDIO20_DESC_CLK_SRC_LEN + \
    TUD_AUDIO20_DESC_INPUT_TERM_LEN + \
    TUD_AUDIO20_DESC_FEATURE_UNIT_LEN(2) + \
    TUD_AUDIO20_DESC_OUTPUT_TERM_LEN + \
    TUD_AUDIO20_DESC_INPUT_TERM_LEN + \
    TUD_AUDIO20_DESC_OUTPUT_TERM_LEN)

#define UAC2_AS_ALT_STREAM_LEN ( \
    TUD_AUDIO20_DESC_STD_AS_LEN + \
    TUD_AUDIO20_DESC_CS_AS_INT_LEN + \
    TUD_AUDIO20_DESC_TYPE_I_FORMAT_LEN + \
    TUD_AUDIO20_DESC_STD_AS_ISO_EP_LEN + \
    TUD_AUDIO20_DESC_CS_AS_ISO_EP_LEN)

#define UAC2_AUDIO_FUNC_DESC_LEN ( \
    TUD_AUDIO20_DESC_IAD_LEN + \
    TUD_AUDIO20_DESC_STD_AC_LEN + \
    TUD_AUDIO20_DESC_CS_AC_LEN + \
    UAC2_CS_AC_UNITS_LEN + \
    /* Speaker AS Alt 0 + Alt 1 (16b) + Alt 2 (24b) */ \
    TUD_AUDIO20_DESC_STD_AS_LEN + \
    (2 * UAC2_AS_ALT_STREAM_LEN) + \
    /* Microphone AS Alt 0 + Alt 1 (16b) + Alt 2 (24b) */ \
    TUD_AUDIO20_DESC_STD_AS_LEN + \
    (2 * UAC2_AS_ALT_STREAM_LEN))

#define UAC2_CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + UAC2_AUDIO_FUNC_DESC_LEN)

#define UAC2_AS_ALT_DESCRIPTOR(_itf, _alt, _stridx, _term_id, _subslot_bytes, _bit_res, _ep_addr, _ep_attr, _ep_max_sz) \
    TUD_AUDIO20_DESC_STD_AS_INT(_itf, _alt, 0x01, _stridx), \
    TUD_AUDIO20_DESC_CS_AS_INT(_term_id, AUDIO20_CTRL_NONE, AUDIO20_FORMAT_TYPE_I, \
                               AUDIO20_DATA_FORMAT_TYPE_I_PCM, 2, UAC2_CHANNEL_CFG_STEREO, 0x00), \
    TUD_AUDIO20_DESC_TYPE_I_FORMAT(_subslot_bytes, _bit_res), \
    TUD_AUDIO20_DESC_STD_AS_ISO_EP(_ep_addr, _ep_attr, _ep_max_sz, 0x01), \
    TUD_AUDIO20_DESC_CS_AS_ISO_EP(AUDIO20_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK, AUDIO20_CTRL_NONE, \
                                  AUDIO20_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC, 0x0001)

#define UAC2_PURE_STEREO_CONFIG_DESCRIPTOR() \
    TUD_CONFIG_DESCRIPTOR(1, UAC1_ITF_NUM_TOTAL, 0, UAC2_CONFIG_TOTAL_LEN, 0x00, 100), \
    /* Interface Association Descriptor */ \
    TUD_AUDIO20_DESC_IAD(UAC1_ITF_NUM_AC, UAC1_ITF_NUM_TOTAL, 0x00), \
    /* Interface 0: Standard AC (Protocol V2) */ \
    TUD_AUDIO20_DESC_STD_AC(UAC1_ITF_NUM_AC, 0x00, UAC1_STRID_AC_INTERFACE), \
    /* Class-Specific AC Header (bcdADC = 0x0200, IO_BOX) */ \
    TUD_AUDIO20_DESC_CS_AC(0x0200, AUDIO20_FUNC_IO_BOX, UAC2_CS_AC_UNITS_LEN, AUDIO20_CTRL_NONE), \
    /* Shared Clock Source (16 / 32 / 44.1 / 48 kHz programmable) */ \
    TUD_AUDIO20_DESC_CLK_SRC(UAC2_ENTITY_CLOCK_SOURCE, AUDIO20_CLOCK_SOURCE_ATT_INT_PRO_CLK, \
                             UAC2_CLK_CTRL_MASK, 0x00, UAC2_STRID_CLOCK_SOURCE), \
    /* Speaker Terminals & Feature Unit */ \
    TUD_AUDIO20_DESC_INPUT_TERM(UAC1_ENTITY_SPK_INPUT_TERMINAL, AUDIO_TERM_TYPE_USB_STREAMING, \
                                UAC1_ENTITY_MIC_OUTPUT_TERMINAL, UAC2_ENTITY_CLOCK_SOURCE, \
                                2, UAC2_CHANNEL_CFG_STEREO, 0x00, 0x0000, 0x00), \
    TUD_AUDIO20_DESC_FEATURE_UNIT(UAC1_ENTITY_SPK_FEATURE_UNIT, UAC1_ENTITY_SPK_INPUT_TERMINAL, 0x00, \
                                  UAC2_FU_CTRL_RW, UAC2_FU_CTRL_RW, UAC2_FU_CTRL_RW), \
    TUD_AUDIO20_DESC_OUTPUT_TERM(UAC1_ENTITY_SPK_OUTPUT_TERMINAL, AUDIO_TERM_TYPE_OUT_HEADPHONES, \
                                 0x00, UAC1_ENTITY_SPK_FEATURE_UNIT, UAC2_ENTITY_CLOCK_SOURCE, 0x0000, 0x00), \
    /* Microphone Terminals */ \
    TUD_AUDIO20_DESC_INPUT_TERM(UAC1_ENTITY_MIC_INPUT_TERMINAL, AUDIO_TERM_TYPE_IN_GENERIC_MIC, \
                                0x00, UAC2_ENTITY_CLOCK_SOURCE, \
                                2, UAC2_CHANNEL_CFG_STEREO, 0x00, 0x0000, 0x00), \
    TUD_AUDIO20_DESC_OUTPUT_TERM(UAC1_ENTITY_MIC_OUTPUT_TERMINAL, AUDIO_TERM_TYPE_USB_STREAMING, \
                                 UAC1_ENTITY_SPK_INPUT_TERMINAL, UAC1_ENTITY_MIC_INPUT_TERMINAL, \
                                 UAC2_ENTITY_CLOCK_SOURCE, 0x0000, 0x00), \
    /* Interface 1: Speaker AS Alt 0 (idle), Alt 1 (16-bit), Alt 2 (24-bit) */ \
    TUD_AUDIO20_DESC_STD_AS_INT(UAC1_ITF_NUM_AS_SPK, 0x00, 0x00, UAC1_STRID_SPK_INTERFACE), \
    UAC2_AS_ALT_DESCRIPTOR(UAC1_ITF_NUM_AS_SPK, 0x01, UAC1_STRID_SPK_INTERFACE, UAC1_ENTITY_SPK_INPUT_TERMINAL, \
                           2, 16, UAC1_EP_SPK_OUT, \
                           (uint8_t)(TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ADAPTIVE | TUSB_ISO_EP_ATT_DATA), \
                           UAC2_EP_MAX_16B), \
    UAC2_AS_ALT_DESCRIPTOR(UAC1_ITF_NUM_AS_SPK, 0x02, UAC1_STRID_SPK_INTERFACE, UAC1_ENTITY_SPK_INPUT_TERMINAL, \
                           3, 24, UAC1_EP_SPK_OUT, \
                           (uint8_t)(TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ADAPTIVE | TUSB_ISO_EP_ATT_DATA), \
                           UAC2_EP_MAX_24B), \
    /* Interface 2: Microphone AS Alt 0 (idle), Alt 1 (16-bit), Alt 2 (24-bit) */ \
    TUD_AUDIO20_DESC_STD_AS_INT(UAC1_ITF_NUM_AS_MIC, 0x00, 0x00, UAC1_STRID_MIC_INTERFACE), \
    UAC2_AS_ALT_DESCRIPTOR(UAC1_ITF_NUM_AS_MIC, 0x01, UAC1_STRID_MIC_INTERFACE, UAC1_ENTITY_MIC_OUTPUT_TERMINAL, \
                           2, 16, UAC1_EP_MIC_IN, \
                           (uint8_t)(TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ASYNCHRONOUS | TUSB_ISO_EP_ATT_DATA), \
                           UAC2_EP_MAX_16B), \
    UAC2_AS_ALT_DESCRIPTOR(UAC1_ITF_NUM_AS_MIC, 0x02, UAC1_STRID_MIC_INTERFACE, UAC1_ENTITY_MIC_OUTPUT_TERMINAL, \
                           3, 24, UAC1_EP_MIC_IN, \
                           (uint8_t)(TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ASYNCHRONOUS | TUSB_ISO_EP_ATT_DATA), \
                           UAC2_EP_MAX_24B)
