#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "usb_descriptors.h"

#ifndef BOARD_TUD_RHPORT
#define BOARD_TUD_RHPORT      0
#endif
#define BOARD_TUD_MAX_SPEED   OPT_MODE_FULL_SPEED

#ifndef CFG_TUSB_OS
#define CFG_TUSB_OS           OPT_OS_PICO
#endif
#define CFG_TUSB_DEBUG        0
#define CFG_TUD_ENABLED       1
#define CFG_TUD_MAX_SPEED     BOARD_TUD_MAX_SPEED

#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN    __attribute__ ((aligned(4)))
#define CFG_TUD_ENDPOINT0_SIZE 64

//------------- CLASS -------------//
#define CFG_TUD_CDC           1
#define CFG_TUD_MSC           0
#define CFG_TUD_HID           0
#define CFG_TUD_MIDI          0
#define CFG_TUD_AUDIO         1
#define CFG_TUD_VENDOR        1

#define CFG_TUD_CDC_RX_BUFSIZE 256
#define CFG_TUD_CDC_TX_BUFSIZE 2048
#define CFG_TUD_CDC_EP_BUFSIZE 64

#define CFG_TUD_VENDOR_RX_BUFSIZE 256
#define CFG_TUD_VENDOR_TX_BUFSIZE 2048
#define CFG_TUD_VENDOR_EPSIZE     64

//------------- AUDIO -------------//
#define CFG_TUD_AUDIO_FUNC_1_DESC_LEN       TUD_AUDIO_ECM_DESC_LEN
#define CFG_TUD_AUDIO_FUNC_1_N_AS_INT       2
#define CFG_TUD_AUDIO_FUNC_1_CTRL_BUF_SZ    64

#define CFG_TUD_AUDIO_ENABLE_EP_IN          1
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX   EP_SZ_MAX
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ (4 * EP_SZ_MAX)
#define CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL    1

#define CFG_TUD_AUDIO_ENABLE_EP_OUT         1
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX  EP_SZ_MAX
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ (4 * EP_SZ_MAX)

#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP    1
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_FORMAT_CORRECTION 0

#ifdef __cplusplus
}
#endif

#endif
