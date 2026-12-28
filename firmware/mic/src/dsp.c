// Capture DSP. See dsp.h for the signal chain.
#if defined(PICO_ON_DEVICE) && PICO_ON_DEVICE
#include "pico.h"
#define DSP_RAMFUNC(f) __not_in_flash_func(f)   // hot code runs from SRAM, not XIP flash
#endif
#include "dsp.h"
#include <math.h>
#include <string.h>

#define HMAX 256u               // hop (block) at 96 kHz
#define NMAX (2u * HMAX)        // STFT frame
#define SB   16u                // sub-block for gains and detectors
#define FS24 8388608.0f

dsp_cfg_t g_dsp_cfg;

/* ------------------------------------------------------------------ */
/* configuration and shared state                                       */
/* ------------------------------------------------------------------ */
static uint32_t s_fs = 48000, s_hop = 128, s_n = 256;
static dsp_cfg_t s_cur;                 // config the running state was built for
static bool s_dyn_on, s_nr_on;

void dsp_cfg_defaults(dsp_cfg_t *c) {
    memset(c, 0, sizeof *c);
    c->automatch = 1;
    c->hpf = DSP_HPF_OFF;
    c->out_mode = DSP_OUT_STEREO;
    c->nr = 0;
    c->nr_depth_db = 12;
    c->gate = 0;
    c->gate_margin_db = 10;
    c->gate_range_db = 20;
    c->agc = 0;
    c->agc_target_db = -20;
    c->agc_max_db = 18;
}

static int8_t clampi(int v, int lo, int hi) { return (int8_t)(v < lo ? lo : v > hi ? hi : v); }
void dsp_cfg_clamp(dsp_cfg_t *c) {
    c->automatch = c->automatch ? 1 : 0;
    c->hpf = (uint8_t)clampi(c->hpf, 0, 2);
    c->out_mode = (uint8_t)clampi(c->out_mode, 0, 1);
    c->nr = c->nr ? 1 : 0;
    c->nr_depth_db = clampi(c->nr_depth_db, 0, 24);
    c->gate = c->gate ? 1 : 0;
    c->gate_margin_db = clampi(c->gate_margin_db, 3, 30);
    c->gate_range_db = clampi(c->gate_range_db, 3, 60);
    c->agc = c->agc ? 1 : 0;
    c->agc_target_db = clampi(c->agc_target_db, -30, -10);
    c->agc_max_db = clampi(c->agc_max_db, 0, 30);
}

static inline float db2lin(float db) { return exp2f(db * 0.16609640474f); }   // 10^(db/20)
static inline float pw2db(float p)   { return 4.342944819f * logf(p + 1e-20f); } // 10log10(p)
static inline float coef(float tau_s, float n) { return 1.0f - expf(-n / (tau_s * (float)s_fs)); }

/* ------------------------------------------------------------------ */
/* A/B match estimator                                                  */
/* ------------------------------------------------------------------ */
static float s_match_db;               // raw A minus raw B, dB
static uint32_t s_match_n;             // accepted blocks (drives the step size)
static float s_est_hp_x[2], s_est_hp_y[2], s_est_lp[2];
static float s_est_hp_a, s_est_lp_a;
static uint32_t s_est_dec;            // estimator decimation to ~12 kHz

float dsp_match_get(void) { return s_match_db; }
void dsp_match_set(float db) {
    if (db > 8.0f) db = 8.0f;
    if (db < -8.0f) db = -8.0f;
    s_match_db = db;
    s_match_n = (db == 0.0f) ? 0 : 2000;   // a restored value moves slowly
}

/* ------------------------------------------------------------------ */
/* low-cut biquad                                                       */
/* ------------------------------------------------------------------ */
static float s_bq_b0, s_bq_b1, s_bq_b2, s_bq_a1, s_bq_a2;
static float s_bq_z1[2], s_bq_z2[2];

static void hpf_design(float fc) {
    const float q = 0.70710678f;
    float w0 = 6.28318531f * fc / (float)s_fs;
    float cw = cosf(w0), al = sinf(w0) / (2.0f * q);
    float a0 = 1.0f + al;
    s_bq_b0 = (1.0f + cw) * 0.5f / a0;
    s_bq_b1 = -(1.0f + cw) / a0;
    s_bq_b2 = s_bq_b0;
    s_bq_a1 = -2.0f * cw / a0;
    s_bq_a2 = (1.0f - al) / a0;
    s_bq_z1[0] = s_bq_z1[1] = s_bq_z2[0] = s_bq_z2[1] = 0.0f;
}

/* ------------------------------------------------------------------ */
/* FFT: complex radix-2 of size N/2 + real-signal packing                */
/* ------------------------------------------------------------------ */
static float s_twf[4 * NMAX / 2];       // per fused pass: W1(k), W2(k) interleaved (re,im,re,im)
static float s_rt[NMAX + 2];            // e^{-j2πk/N}, k = 0..M, interleaved
static uint16_t s_brev[NMAX / 2];
static float s_win[NMAX];               // sqrt-Hann
static uint32_t s_log2m;

static void fft_setup(uint32_t n) {
    uint32_t m = n / 2, bits = 0;
    while ((1u << bits) < m) bits++;
    s_log2m = bits;
    float *tw = s_twf;
    for (uint32_t h = (bits & 1) ? 2 : 4; h < m; h *= 4) {
        for (uint32_t k = 0; k < h; k++) {
            double a1 = -6.283185307179586 * k / (2.0 * h), a2 = -6.283185307179586 * k / (4.0 * h);
            *tw++ = (float)cos(a1); *tw++ = (float)sin(a1);
            *tw++ = (float)cos(a2); *tw++ = (float)sin(a2);
        }
    }
    for (uint32_t k = 0; k <= m; k++) {
        double a = -6.283185307179586 * k / n;
        s_rt[2 * k] = (float)cos(a);
        s_rt[2 * k + 1] = (float)sin(a);
    }
    for (uint32_t i = 0; i < m; i++) {
        uint32_t r = 0;
        for (uint32_t b = 0; b < bits; b++) if (i & (1u << b)) r |= 1u << (bits - 1 - b);
        s_brev[i] = (uint16_t)r;
    }
    for (uint32_t i = 0; i < n; i++)
        s_win[i] = (float)sqrt(0.5 - 0.5 * cos(6.283185307179586 * i / n));
}

// In-place forward complex FFT of size m on interleaved z, input already in bit-reversed order.
// Radix-2 decimation in time, two stages fused per pass (radix-2^2).
static void DSP_RAMFUNC(cfft_br)(float *z, uint32_t m) {
    uint32_t h;
    if (s_log2m & 1) {                  // odd number of stages: one plain radix-2 stage first
        for (uint32_t i = 0; i < 2 * m; i += 4) {
            float ar = z[i], ai = z[i + 1], br = z[i + 2], bi = z[i + 3];
            z[i] = ar + br; z[i + 1] = ai + bi; z[i + 2] = ar - br; z[i + 3] = ai - bi;
        }
        h = 2;
    } else {                            // first two stages, all twiddles trivial
        for (uint32_t i = 0; i < 2 * m; i += 8) {
            float ar = z[i], ai = z[i + 1], br = z[i + 2], bi = z[i + 3];
            float cr = z[i + 4], ci = z[i + 5], dr = z[i + 6], di = z[i + 7];
            float a1r = ar + br, a1i = ai + bi, b1r = ar - br, b1i = ai - bi;
            float c1r = cr + dr, c1i = ci + di, d1r = cr - dr, d1i = ci - di;
            z[i] = a1r + c1r;     z[i + 1] = a1i + c1i;
            z[i + 4] = a1r - c1r; z[i + 5] = a1i - c1i;
            z[i + 2] = b1r + d1i; z[i + 3] = b1i - d1r;     // b1 + (-j) d1
            z[i + 6] = b1r - d1i; z[i + 7] = b1i + d1r;
        }
        h = 4;
    }
    const float *tw = s_twf;
    for (; h < m; h *= 4) {
        for (uint32_t i = 0; i < m; i += 4 * h) {
            float *pa = &z[2 * i], *pb = pa + 2 * h, *pc = pb + 2 * h, *pd = pc + 2 * h;
            const float *w = tw;
            for (uint32_t k = 0; k < h; k++, w += 4) {
                float w1r = w[0], w1i = w[1], w2r = w[2], w2i = w[3];
                float ar = pa[2 * k], ai = pa[2 * k + 1];
                float br = pb[2 * k], bi = pb[2 * k + 1];
                float cr = pc[2 * k], ci = pc[2 * k + 1];
                float dr = pd[2 * k], di = pd[2 * k + 1];
                float tbr = br * w1r - bi * w1i, tbi = br * w1i + bi * w1r;
                float tdr = dr * w1r - di * w1i, tdi = dr * w1i + di * w1r;
                float a1r = ar + tbr, a1i = ai + tbi, b1r = ar - tbr, b1i = ai - tbi;
                float c1r = cr + tdr, c1i = ci + tdi, d1r = cr - tdr, d1i = ci - tdi;
                float tcr = c1r * w2r - c1i * w2i, tci = c1r * w2i + c1i * w2r;
                float uer = d1r * w2r - d1i * w2i, uei = d1r * w2i + d1i * w2r;
                pa[2 * k] = a1r + tcr; pa[2 * k + 1] = a1i + tci;
                pc[2 * k] = a1r - tcr; pc[2 * k + 1] = a1i - tci;
                pb[2 * k] = b1r + uei; pb[2 * k + 1] = b1i - uer;   // b1 + (-j) W2 d1
                pd[2 * k] = b1r - uei; pd[2 * k + 1] = b1i + uer;
            }
        }
        tw += 4 * h;
    }
}

// x[n] = src[n] * win[n] (n = 0..N-1) -> X[k], k = 0..N/2, interleaved into buf (N+2 floats)
static void DSP_RAMFUNC(rfft_win)(const float *src, const float *win, float *buf, uint32_t n) {
    uint32_t m = n / 2;
    for (uint32_t i = 0; i < m; i++) {  // z[i] = x[2i] + j x[2i+1], stored bit-reversed
        uint32_t j = s_brev[i];
        buf[2 * j] = src[2 * i] * win[2 * i];
        buf[2 * j + 1] = src[2 * i + 1] * win[2 * i + 1];
    }
    cfft_br(buf, m);
    float z0r = buf[0], z0i = buf[1];
    for (uint32_t k = 1; k <= m / 2; k++) {
        uint32_t k2 = m - k;
        float zr = buf[2 * k], zi = buf[2 * k + 1];
        float cr = buf[2 * k2], ci = -buf[2 * k2 + 1];          // conj Z[m-k]
        // X[k]
        float er = 0.5f * (zr + cr), ei = 0.5f * (zi + ci);
        float orr = 0.5f * (zi - ci), oi = -0.5f * (zr - cr);   // O = -j(Zk - Zc)/2
        float wr = s_rt[2 * k], wi = s_rt[2 * k + 1];
        float xr = er + orr * wr - oi * wi, xi = ei + orr * wi + oi * wr;
        // X[m-k] from the mirrored pair
        float zr2 = cr, zi2 = -ci;                                // Z[m-k]
        float cr2 = zr, ci2 = -zi;                                // conj Z[k]
        float er2 = 0.5f * (zr2 + cr2), ei2 = 0.5f * (zi2 + ci2);
        float or2 = 0.5f * (zi2 - ci2), oi2 = -0.5f * (zr2 - cr2);
        float wr2 = s_rt[2 * k2], wi2 = s_rt[2 * k2 + 1];
        float xr2 = er2 + or2 * wr2 - oi2 * wi2, xi2 = ei2 + or2 * wi2 + oi2 * wr2;
        buf[2 * k] = xr;   buf[2 * k + 1] = xi;
        buf[2 * k2] = xr2; buf[2 * k2 + 1] = xi2;
    }
    buf[0] = z0r + z0i; buf[1] = 0.0f;          // DC
    buf[2 * m] = z0r - z0i; buf[2 * m + 1] = 0.0f;   // Nyquist
}

// inverse of rfft_win, includes the 1/N scale; X in buf (N+2 floats) -> x[0..N-1] in dst
static float s_zbuf[NMAX];
static void DSP_RAMFUNC(irfft)(const float *buf, float *dst, uint32_t n) {
    uint32_t m = n / 2;
    float *z = s_zbuf;
    // k = 0: E = (X0 + Xm)/2, O = (X0 - Xm)/2, Z0 = E + jO; store conj
    {
        float x0 = buf[0], xm = buf[2 * m];
        z[0] = 0.5f * (x0 + xm);
        z[1] = -0.5f * (x0 - xm);
    }
    for (uint32_t k = 1; k <= m / 2; k++) {
        uint32_t k2 = m - k;
        float ar = buf[2 * k], ai = buf[2 * k + 1];
        float br = buf[2 * k2], bi = buf[2 * k2 + 1];
        // Z[k] = E + jO, E = (X[k] + conj X[m-k])/2, O = (X[k] - conj X[m-k])/2 * W^{-k}
        float er = 0.5f * (ar + br), ei = 0.5f * (ai - bi);
        float dr = 0.5f * (ar - br), di = 0.5f * (ai + bi);
        float wr = s_rt[2 * k], wi = -s_rt[2 * k + 1];
        float orr = dr * wr - di * wi, oi = dr * wi + di * wr;
        uint32_t j = s_brev[k], j2 = s_brev[k2];
        z[2 * j] = er - oi;  z[2 * j + 1] = -(ei + orr);       // conj, for the forward-FFT inverse trick
        // Z[m-k]: E' = conj E, O' = (X[m-k] - conj X[k])/2 * W^{-(m-k)}
        float wr2 = s_rt[2 * k2], wi2 = -s_rt[2 * k2 + 1];
        float or2 = -dr * wr2 - di * wi2, oi2 = -dr * wi2 + di * wr2;
        z[2 * j2] = er - oi2; z[2 * j2 + 1] = -(-ei + or2);
    }
    cfft_br(z, m);                      // FFT of conj -> conj of IFFT * m
    float sc = 1.0f / (float)m;
    for (uint32_t i = 0; i < m; i++) {
        dst[2 * i] = z[2 * i] * sc;
        dst[2 * i + 1] = -z[2 * i + 1] * sc;
    }
}

/* ------------------------------------------------------------------ */
/* spectral noise reduction on M                                        */
/* ------------------------------------------------------------------ */
static float s_hist[NMAX], s_ola[HMAX], s_fbuf[NMAX + 2];
#define NB_MAX (NMAX / 2 + 1)
#define MS_U   10u                      // minimum statistics: U sub-windows of V frames
#define MS_V   48u                      // 48 x 2.67 ms = 128 ms, whole window ~1.3 s
static float s_ps[NB_MAX], s_minc[NB_MAX], s_minr[MS_U][NB_MAX], s_ringmin[NB_MAX], s_sprev[NB_MAX];
static uint32_t s_ms_frame, s_ms_sub;
static bool s_nr_first;
static float s_nr_db;
float g_nr_bias = 2.5f;                 // min-statistics bias compensation (tuned on noise)

static void nr_reset(void) {
    memset(s_hist, 0, sizeof s_hist);   // s_ola holds the second half of the previous frame
    memset(s_ola, 0, sizeof s_ola);
    memset(s_sprev, 0, sizeof s_sprev);
    s_ms_frame = s_ms_sub = 0;
    s_nr_first = true;
    s_nr_db = 0.0f;
}

// m[0..H) in, out[0..H) out, delayed by H
static void DSP_RAMFUNC(nr_process)(const float *m, float *out, float gmin) {
    const uint32_t h = s_hop, n = s_n, nb = h + 1;
    memmove(s_hist, s_hist + h, h * sizeof(float));
    memcpy(s_hist + h, m, h * sizeof(float));
    rfft_win(s_hist, s_win, s_fbuf, n);

    const float a_dd = 0.98f, a_ps = 0.85f, bias = g_nr_bias;
    const bool first = s_nr_first;
    const bool sub_end = (++s_ms_frame >= MS_V);
    float pin = 1e-20f, pout = 1e-20f;
    for (uint32_t k = 0; k < nb; k++) {
        float re = s_fbuf[2 * k], im = s_fbuf[2 * k + 1];
        float p = re * re + im * im;
        float ps;
        if (first) {
            ps = p;
            s_minc[k] = p;
            for (uint32_t u = 0; u < MS_U; u++) s_minr[u][k] = p;
            s_ringmin[k] = p;
        } else {
            ps = a_ps * s_ps[k] + (1.0f - a_ps) * p;
            if (ps < s_minc[k]) s_minc[k] = ps;
        }
        s_ps[k] = ps;
        float mn = s_minc[k] < s_ringmin[k] ? s_minc[k] : s_ringmin[k];
        if (sub_end) {
            s_minr[s_ms_sub][k] = s_minc[k];
            s_minc[k] = ps;
            float r = s_minr[0][k];
            for (uint32_t u = 1; u < MS_U; u++) if (s_minr[u][k] < r) r = s_minr[u][k];
            s_ringmin[k] = r;
        }
        float lam = bias * mn + 1e-6f;
        // decision-directed Wiener gain: xi = num/lam, G = xi/(1+xi) = num/(lam+num)
        float ex = p - lam; if (ex < 0.0f) ex = 0.0f;
        float num = a_dd * s_sprev[k] + (1.0f - a_dd) * ex;
        float g = num / (lam + num);
        if (g < gmin) g = gmin;
        float g2p = g * g * p;
        s_sprev[k] = g2p;
        s_fbuf[2 * k] = re * g;
        s_fbuf[2 * k + 1] = im * g;
        pin += p; pout += g2p;
    }
    if (sub_end) { s_ms_frame = 0; if (++s_ms_sub >= MS_U) s_ms_sub = 0; }
    s_nr_first = false;
    s_nr_db = pw2db(pout / pin);
    irfft(s_fbuf, s_fbuf, n);
    const uint32_t hh = h;
    for (uint32_t i = 0; i < hh; i++) out[i] = s_ola[i] + s_fbuf[i] * s_win[i];
    for (uint32_t i = 0; i < hh; i++) s_ola[i] = s_fbuf[hh + i] * s_win[hh + i];
}

/* ------------------------------------------------------------------ */
/* detectors, gate, AGC, limiter state                                  */
/* ------------------------------------------------------------------ */
static float s_env, s_floor_db, s_level_db;
static uint32_t s_hold;                 // sub-blocks of gate hold left
static bool s_voice;
static float s_gate_g, s_agc_db, s_agc_env, s_lim_g, s_lim_min;
static float s_gate_prev, s_agc_prev;
static float s_dly_s[HMAX];             // S delayed by H when M goes through the NR
static float s_dly_m[HMAX];             // M delayed by H when the NR is off
static float s_stash[2][SB];            // limiter look-ahead (one sub-block)

static float s_pk_in[2], s_pk_out[2];

static void dyn_reset(void) {
    s_gate_g = 1.0f; s_gate_prev = 1.0f;
    s_agc_prev = db2lin(s_agc_db);
    s_lim_g = 1.0f;
    memset(s_dly_s, 0, sizeof s_dly_s);
    memset(s_dly_m, 0, sizeof s_dly_m);
    memset(s_stash, 0, sizeof s_stash);
}

void dsp_init(uint32_t fs) {
    s_fs = fs;
    s_hop = fs >= 88200 ? 256 : 128;
    s_n = 2 * s_hop;
    fft_setup(s_n);
    s_cur = g_dsp_cfg;
    hpf_design(s_cur.hpf == DSP_HPF_120 ? 120.0f : 80.0f);
    s_est_dec = fs / 12000u;
    s_est_hp_a = expf(-6.2831853f * 150.0f * (float)s_est_dec / (float)fs);
    s_est_lp_a = expf(-6.2831853f * 4000.0f * (float)s_est_dec / (float)fs);
    memset(s_est_hp_x, 0, sizeof s_est_hp_x);
    memset(s_est_hp_y, 0, sizeof s_est_hp_y);
    memset(s_est_lp, 0, sizeof s_est_lp);
    s_env = 1e-9f; s_floor_db = -60.0f; s_level_db = -90.0f; s_hold = 0; s_voice = false;
    s_agc_db = 0.0f; s_agc_env = 1e-9f;
    s_lim_min = 1.0f;
    s_nr_on = s_dyn_on = false;
    nr_reset();
    dyn_reset();
}

uint32_t dsp_hop(void) { return s_hop; }

static bool cfg_active(const dsp_cfg_t *c) {
    return c->automatch || c->hpf || c->out_mode || c->nr || c->gate || c->agc;
}
bool dsp_active(void) { return cfg_active(&g_dsp_cfg); }

/* ------------------------------------------------------------------ */
/* one block                                                            */
/* ------------------------------------------------------------------ */
static float s_a[HMAX], s_b[HMAX], s_m[HMAX], s_s[HMAX], s_md[HMAX], s_sd[HMAX];
static float s_yl[HMAX], s_yr[HMAX];
static float s_pwsb[HMAX / SB];         // mean square of M per sub-block
static float s_gsb[HMAX / SB];          // gate gain at the end of each sub-block
static uint8_t s_vsb[HMAX / SB];        // level clearly above the floor right now (no hold)

static inline int32_t to24(float v) {
    if (v > 8388607.0f) v = 8388607.0f;
    if (v < -8388608.0f) v = -8388608.0f;
    return (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));   // round half away from zero, inline
}

// A/B match estimator on the raw input, decimated to ~12 kHz (aliasing is identical in both
// channels for an acoustic source, so the level ratio survives; self-noise lowers rho only).
static void DSP_RAMFUNC(estimator)(const int32_t *in, float blk_pk, uint32_t nvoice) {
    const uint32_t h = s_hop, d = s_est_dec;
    float ea = 0, eb = 0, eab = 0;
    float hx0 = s_est_hp_x[0], hx1 = s_est_hp_x[1], hy0 = s_est_hp_y[0], hy1 = s_est_hp_y[1];
    float lp0 = s_est_lp[0], lp1 = s_est_lp[1];
    const float ha = s_est_hp_a, la = s_est_lp_a;
    for (uint32_t i = 0; i < h; i += d) {
        float x0 = (float)in[2 * i], x1 = (float)in[2 * i + 1];
        hy0 = ha * (hy0 + x0 - hx0); hx0 = x0;
        hy1 = ha * (hy1 + x1 - hx1); hx1 = x1;
        lp0 = hy0 + la * (lp0 - hy0);
        lp1 = hy1 + la * (lp1 - hy1);
        ea += lp0 * lp0; eb += lp1 * lp1; eab += lp0 * lp1;
    }
    s_est_hp_x[0] = hx0; s_est_hp_x[1] = hx1; s_est_hp_y[0] = hy0; s_est_hp_y[1] = hy1;
    s_est_lp[0] = lp0; s_est_lp[1] = lp1;
    if (nvoice * 2 < h / SB) return;                 // voice in at least half the block
    if (blk_pk > 0.8f * FS24) return;                 // near clipping
    if (ea <= 0 || eb <= 0) return;
    float rho = eab / sqrtf(ea * eb);
    if (rho < 0.7f) return;                           // not one coherent acoustic source
    float r = pw2db(ea / eb);
    float err = r - s_match_db;
    if (err > 2.0f) err = 2.0f;
    if (err < -2.0f) err = -2.0f;
    float mu = 1.0f / (float)(s_match_n + 20);
    if (mu < 1.0f / 7500.0f) mu = 1.0f / 7500.0f;     // ~20 s of speech at 375 blocks/s
    s_match_db += mu * err;
    if (s_match_db > 8.0f) s_match_db = 8.0f;
    if (s_match_db < -8.0f) s_match_db = -8.0f;
    s_match_n++;
}

void DSP_RAMFUNC(dsp_process)(const int32_t *in, int32_t *out) {
    const uint32_t h = s_hop, nsb = h / SB;
    dsp_cfg_t c = g_dsp_cfg;

    if (!cfg_active(&c)) {
        float pk0 = s_pk_in[0], pk1 = s_pk_in[1];
        for (uint32_t i = 0; i < h; i++) {
            float a = fabsf((float)in[2 * i]), b = fabsf((float)in[2 * i + 1]);
            if (a > pk0) pk0 = a;
            if (b > pk1) pk1 = b;
        }
        s_pk_in[0] = pk0; s_pk_in[1] = pk1;
        if (pk0 > s_pk_out[0]) s_pk_out[0] = pk0;
        if (pk1 > s_pk_out[1]) s_pk_out[1] = pk1;
        memcpy(out, in, h * 2 * sizeof(int32_t));
        s_cur = c; s_dyn_on = s_nr_on = false;
        return;
    }

    /* config changes that need state rebuilt */
    if (c.hpf != s_cur.hpf && c.hpf) hpf_design(c.hpf == DSP_HPF_120 ? 120.0f : 80.0f);
    const bool dyn = c.nr || c.gate || c.agc;
    const bool nr = c.nr != 0;
    const bool mono = c.out_mode == DSP_OUT_MONO;
    if (dyn && !s_dyn_on) dyn_reset();
    if (nr && !s_nr_on) nr_reset();
    if (nr != s_nr_on && s_dyn_on && dyn) memset(s_dly_m, 0, sizeof s_dly_m);
    s_dyn_on = dyn; s_nr_on = nr; s_cur = c;

    /* pass 1: raw -> match -> low-cut -> A,B and M,S; peaks; M power per sub-block */
    const float ga = c.automatch ? db2lin(-0.5f * s_match_db) : 1.0f;
    const float gb = c.automatch ? db2lin(+0.5f * s_match_db) : 1.0f;
    const bool hpf = c.hpf != 0;
    const float b0 = s_bq_b0, b1 = s_bq_b1, b2 = s_bq_b2, a1 = s_bq_a1, a2 = s_bq_a2;
    float za1 = s_bq_z1[0], za2 = s_bq_z2[0], zb1 = s_bq_z1[1], zb2 = s_bq_z2[1];
    float pk0 = 0, pk1 = 0;
    for (uint32_t j = 0; j < nsb; j++) {
        float pw = 0;
        for (uint32_t i = j * SB; i < (j + 1) * SB; i++) {
            float ra = (float)in[2 * i], rb = (float)in[2 * i + 1];
            float fa = fabsf(ra), fb = fabsf(rb);
            if (fa > pk0) pk0 = fa;
            if (fb > pk1) pk1 = fb;
            float a = ra * ga, b = rb * gb;
            if (hpf) {
                float y = b0 * a + za1; za1 = b1 * a - a1 * y + za2; za2 = b2 * a - a2 * y; a = y;
                y = b0 * b + zb1; zb1 = b1 * b - a1 * y + zb2; zb2 = b2 * b - a2 * y; b = y;
            }
            s_a[i] = a; s_b[i] = b;
            float m = 0.5f * (a + b);
            s_m[i] = m;
            s_s[i] = 0.5f * (a - b);
            pw += m * m;
        }
        s_pwsb[j] = pw * (1.0f / ((float)SB * FS24 * FS24));
    }
    s_bq_z1[0] = za1; s_bq_z2[0] = za2; s_bq_z1[1] = zb1; s_bq_z2[1] = zb2;
    if (pk0 > s_pk_in[0]) s_pk_in[0] = pk0;
    if (pk1 > s_pk_in[1]) s_pk_in[1] = pk1;

    /* detectors on undelayed M: level, noise floor, voice, gate decision */
    const float ka = coef(0.001f, SB), kr = coef(0.030f, SB), kfd = coef(0.050f, SB);
    const float dt = (float)SB / (float)s_fs;
    const float margin = (float)c.gate_margin_db;
    const uint32_t hold_sb = (uint32_t)(0.20f * (float)s_fs / SB);
    const float g_closed = db2lin(-(float)c.gate_range_db);
    const float kg_open = coef(0.001f, SB), kg_close = coef(0.080f, SB);
    uint32_t nvoice = 0;
    for (uint32_t j = 0; j < nsb; j++) {
        float pw = s_pwsb[j];
        s_env += (pw - s_env) * (pw > s_env ? ka : kr);
        float lv = pw2db(s_env);
        s_level_db = lv;
        if (lv < s_floor_db) s_floor_db += (lv - s_floor_db) * kfd;      // follow quiet moments down
        else if (lv < s_floor_db + margin) s_floor_db += 1.0f * dt;      // noise got louder: 1 dB/s
        else s_floor_db += 0.1f * dt;                                    // speech: barely move
        if (s_floor_db < -110.0f) s_floor_db = -110.0f;
        if (s_floor_db > -20.0f) s_floor_db = -20.0f;
        if (lv > s_floor_db + margin) { s_voice = true; s_hold = hold_sb; }
        else if (lv < s_floor_db + margin - 3.0f) {
            if (s_hold) s_hold--; else s_voice = false;
        }
        uint8_t act = lv > s_floor_db + margin;
        s_vsb[j] = act;
        nvoice += act;
        float tgt = (!c.gate || s_voice) ? 1.0f : g_closed;
        s_gate_g += (tgt - s_gate_g) * (tgt > s_gate_g ? kg_open : kg_close);
        s_gsb[j] = s_gate_g;
    }

    if (c.automatch) estimator(in, pk0 > pk1 ? pk0 : pk1, nvoice);

    if (!dyn) {
        float po0 = s_pk_out[0], po1 = s_pk_out[1];
        for (uint32_t i = 0; i < h; i++) {
            float l = mono ? s_m[i] : s_a[i];
            float r = mono ? s_m[i] : s_b[i];
            out[2 * i] = to24(l); out[2 * i + 1] = to24(r);
            float al = fabsf(l), ar = fabsf(r);
            if (al > po0) po0 = al;
            if (ar > po1) po1 = ar;
        }
        s_pk_out[0] = po0; s_pk_out[1] = po1;
        return;
    }

    /* delay paths by H; NR delays M by H itself */
    if (nr) nr_process(s_m, s_md, db2lin(-(float)c.nr_depth_db));
    else {
        memcpy(s_md, s_dly_m, h * sizeof(float));
        memcpy(s_dly_m, s_m, h * sizeof(float));
        s_nr_db = 0.0f;
    }
    if (!mono) {
        memcpy(s_sd, s_dly_s, h * sizeof(float));
        memcpy(s_dly_s, s_s, h * sizeof(float));
    }

    /* AGC on delayed M (after NR); adapts only on clear speech */
    float agc_end[HMAX / SB];
    const float kae = coef(0.150f, SB), kdn = coef(0.25f, SB), kup = coef(1.5f, SB);
    for (uint32_t j = 0; j < nsb; j++) {
        if (c.agc) {
            float pw = 0;
            const float *x = &s_md[j * SB];
            for (uint32_t i = 0; i < SB; i++) pw += x[i] * x[i];
            pw *= 1.0f / ((float)SB * FS24 * FS24);
            if (s_vsb[j] && pw > s_agc_env * 0.01f) {      // skip decays far below the speech level
                s_agc_env += (pw - s_agc_env) * kae;
                float want = (float)c.agc_target_db - pw2db(s_agc_env);
                if (want > (float)c.agc_max_db) want = (float)c.agc_max_db;
                if (want < -12.0f) want = -12.0f;
                s_agc_db += (want - s_agc_db) * (want < s_agc_db ? kdn : kup);
            }
        } else {
            s_agc_db = 0.0f;
        }
        agc_end[j] = db2lin(s_agc_db);
    }

    /* apply gate x AGC with per-sample linear ramps */
    float g0 = s_gate_prev * s_agc_prev;
    for (uint32_t j = 0; j < nsb; j++) {
        float g1 = s_gsb[j] * agc_end[j];
        float dg = (g1 - g0) * (1.0f / SB);
        float g = g0;
        for (uint32_t n = j * SB; n < (j + 1) * SB; n++) {
            g += dg;
            float mm = s_md[n] * g;
            if (mono) { s_yl[n] = mm; s_yr[n] = mm; }
            else { float ss = s_sd[n] * g; s_yl[n] = mm + ss; s_yr[n] = mm - ss; }
        }
        g0 = g1;
    }
    s_gate_prev = s_gsb[nsb - 1];
    s_agc_prev = agc_end[nsb - 1];

    /* look-ahead peak limiter at -1 dBFS (only with AGC), one sub-block of look-ahead */
    if (c.agc) {
        const float ceil = 0.89125094f * FS24;
        const float krel = coef(0.080f, SB);
        float req[HMAX / SB + 1];
        // element 0 = stash (previous block's last sub-block), 1..nsb = this block
        for (uint32_t e = 0; e <= nsb; e++) {
            const float *l = e ? &s_yl[(e - 1) * SB] : s_stash[0];
            const float *r = e ? &s_yr[(e - 1) * SB] : s_stash[1];
            float pk = 0;
            for (uint32_t i = 0; i < SB; i++) {
                float x = fabsf(l[i]), y = fabsf(r[i]);
                if (x > pk) pk = x;
                if (y > pk) pk = y;
            }
            req[e] = pk > ceil ? ceil / pk : 1.0f;
        }
        float tmp[2][SB];
        memcpy(tmp[0], &s_yl[h - SB], sizeof tmp[0]);
        memcpy(tmp[1], &s_yr[h - SB], sizeof tmp[1]);
        memmove(&s_yl[SB], s_yl, (h - SB) * sizeof(float));
        memmove(&s_yr[SB], s_yr, (h - SB) * sizeof(float));
        memcpy(s_yl, s_stash[0], sizeof s_stash[0]);
        memcpy(s_yr, s_stash[1], sizeof s_stash[1]);
        memcpy(s_stash, tmp, sizeof tmp);
        float gl = s_lim_g;
        for (uint32_t j = 0; j < nsb; j++) {
            float t = req[j] < req[j + 1] ? req[j] : req[j + 1];
            float g1 = t < gl ? t : gl + (t - gl) * krel;
            if (g1 > t) g1 = t;
            if (g1 == 1.0f && gl == 1.0f) continue;    // nothing to do
            float dg = (g1 - gl) * (1.0f / SB), g = gl;
            for (uint32_t n = j * SB; n < (j + 1) * SB; n++) {
                g += dg;
                float ge = g > req[j] ? req[j] : g;
                s_yl[n] *= ge;
                s_yr[n] *= ge;
            }
            gl = g1;
            if (gl < s_lim_min) s_lim_min = gl;
        }
        s_lim_g = gl;
    } else {
        s_lim_g = 1.0f;
    }

    float po0 = s_pk_out[0], po1 = s_pk_out[1];
    for (uint32_t i = 0; i < h; i++) {
        float l = s_yl[i], r = s_yr[i];
        out[2 * i] = to24(l); out[2 * i + 1] = to24(r);
        float al = fabsf(l), ar = fabsf(r);
        if (al > po0) po0 = al;
        if (ar > po1) po1 = ar;
    }
    s_pk_out[0] = po0; s_pk_out[1] = po1;
}

void dsp_meter(dsp_meter_t *m, bool reset_peaks) {
    for (int ch = 0; ch < 2; ch++) {
        m->in_pk_db[ch] = 20.0f * log10f(s_pk_in[ch] / FS24 + 1e-9f);
        m->out_pk_db[ch] = 20.0f * log10f(s_pk_out[ch] / FS24 + 1e-9f);
    }
    m->floor_db = s_floor_db;
    m->level_db = s_level_db;
    m->gate_db = 20.0f * log10f(s_gate_g + 1e-9f);
    m->agc_db = s_cur.agc ? s_agc_db : 0.0f;
    m->lim_db = 20.0f * log10f(s_lim_min + 1e-9f);
    m->nr_db = s_cur.nr ? s_nr_db : 0.0f;
    m->match_db = s_match_db;
    m->match_updates = s_match_n;
    m->voice = s_voice;
    uint32_t lat = 0;
    if (cfg_active(&s_cur) && (s_cur.nr || s_cur.gate || s_cur.agc)) lat = s_hop + (s_cur.agc ? SB : 0);
    m->latency = (uint16_t)lat;
    if (reset_peaks) {
        s_pk_in[0] = s_pk_in[1] = s_pk_out[0] = s_pk_out[1] = 0;
        s_lim_min = 1.0f;
    }
}
