#include <string.h>
#include "tusb.h"
#include "usb_descriptors.h"
#include "quirk_os_guessing.h"
#include "pico/unique_id.h"

#define USB_VID   0xCAFE
#define USB_PID   0x4ECD
#define USB_BCD   0x0210   // >= 2.10: BOS descriptor (OS guessing, WebUSB, MS OS 2.0)

tusb_desc_device_t const desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = USB_BCD,
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0200,   // 2.0: new interface; Windows re-reads the MS OS descriptors
    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,
    .bNumConfigurations = 0x01
};

uint8_t const *tud_descriptor_device_cb(void) {
    quirk_os_guessing_desc_device_cb();
    return (uint8_t const *)&desc_device;
}

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_AUDIO_ECM_DESC_LEN + TUD_CDC_DESC_LEN + TUD_VENDOR_DESC_LEN)


// Windows / Linux: 4-byte (16.16) feedback
static uint8_t const desc_configuration_default[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 250),
    TUD_AUDIO_ECM_DESCRIPTOR(2, EPNUM_AUDIO_OUT, EPNUM_AUDIO_IN, EPNUM_AUDIO_FB, 4),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 6, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, 64),
    TUD_VENDOR_DESCRIPTOR(ITF_NUM_VENDOR, 7, EPNUM_VENDOR_OUT, EPNUM_VENDOR_IN, 64)
};

// macOS on full speed wants 3-byte (10.14) feedback
static uint8_t const desc_configuration_osx_fs[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 250),
    TUD_AUDIO_ECM_DESCRIPTOR(2, EPNUM_AUDIO_OUT, EPNUM_AUDIO_IN, EPNUM_AUDIO_FB, 3),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 6, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, 64),
    TUD_VENDOR_DESCRIPTOR(ITF_NUM_VENDOR, 7, EPNUM_VENDOR_OUT, EPNUM_VENDOR_IN, 64)
};

TU_VERIFY_STATIC(sizeof(desc_configuration_default) == CONFIG_TOTAL_LEN, "config length");

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    quirk_os_guessing_desc_configuration_cb();
    if (tud_speed_get() == TUSB_SPEED_FULL && quirk_os_guessing_get() == QUIRK_OS_GUESSING_OSX)
        return desc_configuration_osx_fs;
    return desc_configuration_default;
}

bool tud_audio_feedback_format_correction_cb(uint8_t func_id) {
    (void)func_id;
    return tud_speed_get() == TUSB_SPEED_FULL && quirk_os_guessing_get() == QUIRK_OS_GUESSING_OSX;
}

#define TUD_BOS_USB20_EXT_DESC_LEN 7
#define BOS_TOTAL_LEN (TUD_BOS_DESC_LEN + TUD_BOS_USB20_EXT_DESC_LEN + TUD_BOS_WEBUSB_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN)
#define MS_OS_20_DESC_LEN 0xB2

static uint8_t const desc_bos[] = {
    TUD_BOS_DESCRIPTOR(BOS_TOTAL_LEN, 3),
    0x07, TUSB_DESC_DEVICE_CAPABILITY, DEVICE_CAPABILITY_USB20_EXTENSION, 0x00, 0x00, 0x00, 0x00,
    TUD_BOS_WEBUSB_DESCRIPTOR(VENDOR_REQUEST_WEBUSB, 1),          // landing page = URL index 1
    TUD_BOS_MS_OS_20_DESCRIPTOR(MS_OS_20_DESC_LEN, VENDOR_REQUEST_MICROSOFT)
};

TU_VERIFY_STATIC(sizeof(desc_bos) == BOS_TOTAL_LEN, "BOS length");

// Windows binds WinUSB to the vendor interface by itself (Windows 8.1+), so Chrome / Edge can
// open it through WebUSB without any driver install.
uint8_t const desc_ms_os_20[] = {
    // set header: length, type, Windows version, total length
    U16_TO_U8S_LE(0x000A), U16_TO_U8S_LE(MS_OS_20_SET_HEADER_DESCRIPTOR), U32_TO_U8S_LE(0x06030000), U16_TO_U8S_LE(MS_OS_20_DESC_LEN),
    // configuration subset header
    U16_TO_U8S_LE(0x0008), U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_CONFIGURATION), 0, 0, U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 0x0A),
    // function subset header: first interface of the vendor function
    U16_TO_U8S_LE(0x0008), U16_TO_U8S_LE(MS_OS_20_SUBSET_HEADER_FUNCTION), ITF_NUM_VENDOR, 0, U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 0x0A - 0x08),
    // compatible ID: WINUSB
    U16_TO_U8S_LE(0x0014), U16_TO_U8S_LE(MS_OS_20_FEATURE_COMPATBLE_ID), 'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    // registry property: DeviceInterfaceGUIDs (REG_MULTI_SZ)
    U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 0x0A - 0x08 - 0x08 - 0x14), U16_TO_U8S_LE(MS_OS_20_FEATURE_REG_PROPERTY),
    U16_TO_U8S_LE(0x0007), U16_TO_U8S_LE(0x002A),
    'D', 0x00, 'e', 0x00, 'v', 0x00, 'i', 0x00, 'c', 0x00, 'e', 0x00, 'I', 0x00, 'n', 0x00, 't', 0x00, 'e', 0x00,
    'r', 0x00, 'f', 0x00, 'a', 0x00, 'c', 0x00, 'e', 0x00, 'G', 0x00, 'U', 0x00, 'I', 0x00, 'D', 0x00, 's', 0x00, 0x00, 0x00,
    U16_TO_U8S_LE(0x0050),
    '{', 0x00, 'A', 0x00, '2', 0x00, '4', 0x00, 'A', 0x00, '5', 0x00, '9', 0x00, '7', 0x00, '5', 0x00, '-', 0x00, '9', 0x00, '6', 0x00, 'E', 0x00, 'E', 0x00, '-', 0x00, '4', 0x00, 'D', 0x00, 'F', 0x00, '0', 0x00, '-', 0x00, 'A', 0x00, '9', 0x00, '0', 0x00, '2', 0x00, '-', 0x00, 'E', 0x00, '1', 0x00, 'D', 0x00, '5', 0x00, '9', 0x00, '7', 0x00, '2', 0x00, '9', 0x00, 'B', 0x00, '7', 0x00, 'A', 0x00, 'A', 0x00, '}', 0x00, 0x00, 0x00, 0x00, 0x00
};

TU_VERIFY_STATIC(sizeof(desc_ms_os_20) == MS_OS_20_DESC_LEN, "MS OS 2.0 length");

uint8_t const *tud_descriptor_bos_cb(void) {
    quirk_os_guessing_desc_bos_cb();
    return desc_bos;
}

static char const *string_desc_arr[] = {
    (const char[]){ 0x09, 0x04 },   // 0: English
    "DIY",                          // 1: Manufacturer
    "ECM Desktop Mic",              // 2: Product
    NULL,                           // 3: Serial = chip unique ID
    "ECM Desktop Mic",              // 4: microphone interface
    "ECM Desktop Mic Headphones",   // 5: headphone interface
    "ECM Desktop Mic Console",      // 6: CDC
    "ECM Desktop Mic Config",       // 7: WebUSB vendor interface
};

static uint16_t _desc_str[33];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    quirk_os_guessing_desc_string_cb();
    size_t n;
    if (index == 0) {
        memcpy(&_desc_str[1], string_desc_arr[0], 2);
        n = 1;
    } else if (index == 3) {
        char id[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
        pico_get_unique_board_id_string(id, sizeof id);
        n = strlen(id);
        for (size_t i = 0; i < n; i++) _desc_str[1 + i] = id[i];
    } else {
        if (index >= sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) return NULL;
        const char *s = string_desc_arr[index];
        n = strlen(s);
        if (n > 32) n = 32;
        for (size_t i = 0; i < n; i++) _desc_str[1 + i] = s[i];
    }
    _desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return _desc_str;
}
