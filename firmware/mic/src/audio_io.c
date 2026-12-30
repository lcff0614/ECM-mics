#include "audio_io.h"
#include "board_pins.h"
#include "crash.h"

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

#include "i2s.pio.h"

audio_ctrl_t  g_actl = {
    .play_gain_q16 = { 65536, 65536 },
    .mon_gain_q16 = 65536,
    .out_gain_q16 = { 65536, 65536 },
    .mon_mode = MON_STEREO,
    .mic_mute = false,
};
audio_stats_t g_astat;

static PIO const pio = pio0;
#define SM_TX 0
#define SM_RX 1
static uint off_tx, off_rx;
static volatile uint32_t s_fs = 48000;

static volatile int s_hold, s_held;
static volatile int s_play_flush_req;

/* SPSC rings: indices only ever increase; size is a power of two */
static int32_t cap_buf[CAP_RING_FRAMES * 2];
static volatile uint32_t cap_wr, cap_rd;
static int32_t play_buf[PLAY_RING_FRAMES * 2];
static volatile uint32_t play_wr, play_rd;

/* ------------------------------------------------------------------ */
/* core0 side of the rings                                              */
/* ------------------------------------------------------------------ */
uint32_t cap_available(void) { return cap_wr - cap_rd; }

uint32_t cap_read(int32_t *lr, uint32_t max_frames) {
    uint32_t rd = cap_rd;
    uint32_t n = cap_wr - rd;
    if (n > max_frames) n = max_frames;
    __dmb();
    for (uint32_t i = 0; i < n; i++) {
        uint32_t k = ((rd + i) & (CAP_RING_FRAMES - 1)) * 2;
        lr[2 * i]     = cap_buf[k];
        lr[2 * i + 1] = cap_buf[k + 1];
    }
    __dmb();
    cap_rd = rd + n;
    return n;
}

void cap_flush(void) { cap_rd = cap_wr; }

uint32_t play_level(void) { return play_wr - play_rd; }

uint32_t play_write(const int32_t *lr, uint32_t frames) {
    uint32_t wr = play_wr;
    uint32_t space = PLAY_RING_FRAMES - (wr - play_rd);
    if (frames > space) frames = space;
    for (uint32_t i = 0; i < frames; i++) {
        uint32_t k = ((wr + i) & (PLAY_RING_FRAMES - 1)) * 2;
        play_buf[k]     = lr[2 * i];
        play_buf[k + 1] = lr[2 * i + 1];
    }
    __dmb();
    play_wr = wr + frames;
    return frames;
}

void play_flush(void) {
    uint32_t st = g_stage;
    g_stage = ST_CB_PLAY_FLUSH;
    s_play_flush_req = 1;
    absolute_time_t t = make_timeout_time_ms(5);
    while (s_play_flush_req && !time_reached(t)) tight_loop_contents();
    g_stage = st;
}

/* ------------------------------------------------------------------ */
/* core1: I2S loop, all in RAM                                          */
/* ------------------------------------------------------------------ */
static inline int32_t __not_in_flash_func(sat24)(int64_t v) {
    if (v > 8388607) return 8388607;
    if (v < -8388608) return -8388608;
    return (int32_t)v;
}

static void __not_in_flash_func(core1_main)(void) {
    int32_t peak[2] = { 0, 0 };
    uint32_t frames = 0;

    for (;;) {
        if (s_hold) {
            s_held = 1;
            while (s_hold) tight_loop_contents();
            s_held = 0;
            frames = 0; peak[0] = peak[1] = 0;
        }
        if (s_play_flush_req) {
            play_rd = play_wr;
            s_play_flush_req = 0;
        }
        if (pio_sm_get_rx_fifo_level(pio, SM_RX) < 2) continue;

        int32_t m[2];
        m[0] = ((int32_t)pio_sm_get(pio, SM_RX)) >> 8;   // mic A, 24-bit
        m[1] = ((int32_t)pio_sm_get(pio, SM_RX)) >> 8;   // mic B
        for (int c = 0; c < 2; c++) {
            int32_t a = m[c] < 0 ? -m[c] : m[c];
            if (a > peak[c]) peak[c] = a;
        }
        if (g_actl.mic_mute) { m[0] = 0; m[1] = 0; }

        /* capture ring */
        uint32_t wr = cap_wr;
        if (wr - cap_rd < CAP_RING_FRAMES) {
            uint32_t k = (wr & (CAP_RING_FRAMES - 1)) * 2;
            cap_buf[k] = m[0];
            cap_buf[k + 1] = m[1];
            __dmb();
            cap_wr = wr + 1;
        } else {
            g_astat.cap_overflows++;
        }

        /* playback ring */
        int32_t p[2] = { 0, 0 };
        uint32_t rd = play_rd;
        if (play_wr != rd) {
            __dmb();
            uint32_t k = (rd & (PLAY_RING_FRAMES - 1)) * 2;
            p[0] = play_buf[k];
            p[1] = play_buf[k + 1];
            __dmb();
            play_rd = rd + 1;
        } else {
            g_astat.play_underruns++;
        }

        /* mix: host playback + direct monitor */
        int64_t o0 = ((int64_t)p[0] * g_actl.play_gain_q16[0]) >> 16;
        int64_t o1 = ((int64_t)p[1] * g_actl.play_gain_q16[1]) >> 16;
        int mode = g_actl.mon_mode;
        if (mode != MON_OFF) {
            int32_t g = g_actl.mon_gain_q16;
            int64_t a = ((int64_t)m[0] * g) >> 16;
            int64_t b = ((int64_t)m[1] * g) >> 16;
            if (mode == MON_MONO) { int64_t s = (a + b) >> 1; a = s; b = s; }
            o0 += a;
            o1 += b;
        }
        o0 = (o0 * g_actl.out_gain_q16[0]) >> 16;   // headphone balance (only ever <= 1.0)
        o1 = (o1 * g_actl.out_gain_q16[1]) >> 16;

        if (pio_sm_get_tx_fifo_level(pio, SM_TX) == 0) g_astat.tx_underruns++;
        while (pio_sm_is_tx_fifo_full(pio, SM_TX)) tight_loop_contents();
        pio_sm_put(pio, SM_TX, (uint32_t)sat24(o0) << 8);
        while (pio_sm_is_tx_fifo_full(pio, SM_TX)) tight_loop_contents();
        pio_sm_put(pio, SM_TX, (uint32_t)sat24(o1) << 8);

        if (++frames >= s_fs / 100) {          // publish every 10 ms
            g_astat.peak[0] = peak[0];
            g_astat.peak[1] = peak[1];
            __dmb();
            g_astat.seq++;
            frames = 0; peak[0] = peak[1] = 0;
        }
    }
}

/* ------------------------------------------------------------------ */
/* PIO setup                                                            */
/* ------------------------------------------------------------------ */
static void i2s_start(uint32_t fs) {
    pio_sm_set_enabled(pio, SM_TX, false);
    pio_sm_set_enabled(pio, SM_RX, false);

    pio_sm_config c = i2s_out_program_get_default_config(off_tx);
    sm_config_set_out_pins(&c, PIN_I2S_DIN, 1);
    sm_config_set_sideset_pins(&c, PIN_I2S_FSYNC);
    sm_config_set_out_shift(&c, false, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    // two PIO cycles per BCLK: with a .5 fractional divider the cycles alternate n, n+1,
    // so every BCLK period is still an exact number of system clocks (duty 48/52 %)
    uint32_t div256 = (uint32_t)(((uint64_t)clock_get_hz(clk_sys) * 2u) / fs);   // = clk*256/(fs*128)
    sm_config_set_clkdiv_int_frac8(&c, div256 >> 8, (uint8_t)(div256 & 0xFF));
    pio_sm_init(pio, SM_TX, off_tx + i2s_out_offset_entry_point, &c);
    const uint32_t outs = (1u << PIN_I2S_DIN) | (1u << PIN_I2S_FSYNC) | (1u << PIN_I2S_BCLK);
    pio_sm_set_pins_with_mask(pio, SM_TX, 0, outs);
    pio_sm_set_pindirs_with_mask(pio, SM_TX, ~0u, outs);

    pio_sm_config r = i2s_in_program_get_default_config(off_rx);
    sm_config_set_in_pins(&r, PIN_I2S_SDOUT);
    sm_config_set_in_shift(&r, false, true, 32);
    sm_config_set_fifo_join(&r, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv_int_frac8(&r, 1, 0);
    pio_sm_init(pio, SM_RX, off_rx, &r);
    pio_sm_set_pindirs_with_mask(pio, SM_RX, 0, 1u << PIN_I2S_SDOUT);

    for (int i = 0; i < 8; i++) pio_sm_put(pio, SM_TX, 0);
    pio_enable_sm_mask_in_sync(pio, (1u << SM_TX) | (1u << SM_RX));
}

void audio_io_init(uint32_t fs) {
    s_fs = fs;
    off_tx = pio_add_program(pio, &i2s_out_program);
    off_rx = pio_add_program(pio, &i2s_in_program);
    pio_gpio_init(pio, PIN_I2S_DIN);
    pio_gpio_init(pio, PIN_I2S_FSYNC);
    pio_gpio_init(pio, PIN_I2S_BCLK);
    pio_gpio_init(pio, PIN_I2S_SDOUT);
    gpio_disable_pulls(PIN_I2S_SDOUT);
    i2s_start(fs);
    multicore_launch_core1(core1_main);
}

void audio_io_set_rate(uint32_t fs, void (*adc_off)(void), void (*adc_on)(void)) {
    if (fs == s_fs) return;
    g_stage = ST_RATE_WAIT_HOLD;
    s_hold = 1;
    while (!s_held) tight_loop_contents();
    g_stage = ST_RATE_ADC_OFF;
    if (adc_off) adc_off();
    g_stage = ST_RATE_I2S_START;
    s_fs = fs;
    i2s_start(fs);
    cap_rd = cap_wr;
    play_rd = play_wr;
    g_stage = ST_RATE_SETTLE;
    busy_wait_ms(5);
    g_stage = ST_RATE_ADC_ON;
    if (adc_on) adc_on();
    g_stage = ST_RATE_WAIT_RESUME;
    s_hold = 0;
    while (s_held) tight_loop_contents();
}

uint32_t audio_io_rate(void) { return s_fs; }
