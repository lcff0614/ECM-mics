// UAC2 class callbacks and the USB <-> ring buffer pumps.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t spk_vol[3];   // 1/256 dB, [0] = master
    int8_t  spk_mute[3];
    int16_t mic_vol[3];
    int8_t  mic_mute[3];
} usb_fu_state_t;

extern usb_fu_state_t g_fu;

void     usb_audio_task(void);                 // call often from the main loop
bool     usb_audio_take_rate_request(uint32_t *fs);
bool     usb_audio_take_ctrl_change(void);
uint8_t  usb_audio_mic_alt(void);              // 0 = idle, 1 = 16-bit, 2 = 24-bit
uint8_t  usb_audio_spk_alt(void);
uint32_t usb_audio_cur_rate(void);
