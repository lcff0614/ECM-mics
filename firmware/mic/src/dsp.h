// Capture DSP, runs on core0 between the capture ring and USB.
//
//   raw A,B ── auto-match ── low-cut ──┬─ M/S ── spectral NR (M) ── gate ── AGC ── limiter ── L,R
//                                      └─ (detectors: noise floor, voice activity, A/B match)
//
// Portable C (no Pico SDK calls) so it can be tested on a PC.
// Processes fixed blocks of dsp_hop() frames, interleaved int24 L,R in and out.
// The direct monitor (core1) never goes through this: it stays zero-latency and raw.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifndef DSP_RAMFUNC
#define DSP_RAMFUNC(f) f
#endif

enum { DSP_OUT_STEREO = 0, DSP_OUT_MONO = 1 };
enum { DSP_HPF_OFF = 0, DSP_HPF_80 = 1, DSP_HPF_120 = 2 };

typedef struct {
    uint8_t automatch;      // adapt A/B sensitivity match in the background
    uint8_t hpf;            // DSP_HPF_*
    uint8_t out_mode;       // DSP_OUT_*
    uint8_t nr;             // spectral noise reduction
    int8_t  nr_depth_db;    // max noise attenuation, 0..24 dB
    uint8_t gate;           // noise gate
    int8_t  gate_margin_db; // opens this far above the tracked noise floor, 0..30
    int8_t  gate_range_db;  // attenuation when closed, 0..60
    uint8_t agc;            // automatic level control (+ limiter)
    int8_t  agc_target_db;  // speech RMS target, -30..-10 dBFS
    int8_t  agc_max_db;     // max boost, 0..30 dB
} dsp_cfg_t;

typedef struct {
    float in_pk_db[2];      // raw input peak since last read (dBFS)
    float out_pk_db[2];     // output peak since last read (dBFS)
    float floor_db;         // tracked noise floor, RMS dBFS
    float level_db;         // current short-term level, RMS dBFS
    float gate_db;          // gate gain now (0 = open)
    float agc_db;           // AGC gain now
    float lim_db;           // deepest limiter gain reduction since last read
    float nr_db;            // noise-reduction energy change of the last frame
    float match_db;         // A/B match estimate: raw A level minus raw B level (dB)
    uint32_t match_updates; // accepted estimator blocks since boot
    uint8_t voice;          // voice-activity detector
    uint16_t latency;       // output delay in frames
} dsp_meter_t;

extern dsp_cfg_t g_dsp_cfg;

void     dsp_cfg_defaults(dsp_cfg_t *c);
void     dsp_cfg_clamp(dsp_cfg_t *c);         // after loading from flash
void     dsp_init(uint32_t fs);            // resets all state except the match estimate
uint32_t dsp_hop(void);                    // frames per block: 128 at 48 kHz, 256 at 96 kHz
bool     dsp_active(void);                 // false = bit-exact pass-through
void     dsp_process(const int32_t *in, int32_t *out);   // one block, interleaved L,R
void     dsp_meter(dsp_meter_t *m, bool reset_peaks);
float    dsp_match_get(void);
void     dsp_match_set(float db);          // e.g. restore from flash, or 0 to reset
