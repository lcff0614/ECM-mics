// I2S engine on core1: ADC capture, DAC playback, direct monitor mix.
// Data between cores goes through two single-producer / single-consumer rings.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define CAP_RING_FRAMES   2048u   // power of two
#define PLAY_RING_FRAMES  1024u   // power of two

enum { MON_OFF = 0, MON_STEREO, MON_MONO, MON_COUNT };

typedef struct {
    volatile int32_t  play_gain_q16[2];   // host playback volume per channel (1.0 = 65536)
    volatile int32_t  mon_gain_q16;       // direct monitor level
    volatile int32_t  out_gain_q16[2];    // headphone balance, after the mix (1.0 = 65536)
    volatile int      mon_mode;           // MON_*
    volatile bool     mic_mute;           // mutes the USB capture stream (monitor too)
} audio_ctrl_t;

typedef struct {
    volatile uint32_t seq;                // increments every 10 ms block
    volatile int32_t  peak[2];            // block peak, 24-bit full scale = 8388607
    volatile uint32_t cap_overflows;
    volatile uint32_t play_underruns;
    volatile uint32_t tx_underruns;
} audio_stats_t;

extern audio_ctrl_t  g_actl;
extern audio_stats_t g_astat;

void     audio_io_init(uint32_t fs);
void     audio_io_set_rate(uint32_t fs, void (*adc_off)(void), void (*adc_on)(void));
uint32_t audio_io_rate(void);

// capture ring (core1 -> core0)
uint32_t cap_available(void);
uint32_t cap_read(int32_t *lr, uint32_t max_frames);   // interleaved L,R
void     cap_flush(void);

// playback ring (core0 -> core1)
uint32_t play_level(void);
uint32_t play_write(const int32_t *lr, uint32_t frames);
void     play_flush(void);
