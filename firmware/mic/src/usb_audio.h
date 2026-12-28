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

typedef struct {
    uint32_t blocks;          // DSP blocks processed
    uint32_t out_overflows;   // DSP output dropped because USB did not take it
    uint8_t  load_pct;        // DSP share of real time, last 0.5 s
    uint8_t  load_max;
    uint8_t  overload;        // the noise reduction was switched off because of load
} usb_dsp_stat_t;
extern usb_dsp_stat_t g_dsp_stat;

void     usb_audio_task(void);                 // call often from the main loop
void     usb_audio_dsp_task(void);             // capture DSP, call often from the main loop
void     usb_audio_dsp_reset(uint32_t fs);     // after a sample-rate change
bool     usb_audio_take_rate_request(uint32_t *fs);
bool     usb_audio_take_ctrl_change(void);
uint8_t  usb_audio_mic_alt(void);              // 0 = idle, 1 = 16-bit, 2 = 24-bit
uint8_t  usb_audio_spk_alt(void);
uint32_t usb_audio_cur_rate(void);
