// Host tests for firmware/mic/src/dsp.c
#include "../src/dsp.c"
#include <stdio.h>
#include <stdlib.h>

static double urand(void) { return rand() / (RAND_MAX + 1.0); }
static double grand(void) { double u = urand() + 1e-12, v = urand(); return sqrt(-2 * log(u)) * cos(6.283185307 * v); }
#define FS 48000.0
static double dbfs_rms(const double *x, long n) { double e = 0; for (long i = 0; i < n; i++) e += x[i] * x[i]; return 10 * log10(e / n / (8388608.0 * 8388608.0) + 1e-30); }

/* ---------- signals ---------- */
typedef struct { double *s; char *act; long n; } speech_t;
static speech_t make_speech_p(long n, double fs, double lvl_db, double long_pause) {
    speech_t sp = { calloc(n, sizeof(double)), calloc(n, 1), n };
    long t = (long)(0.3 * fs);
    double ph = 0, hp = 0;
    while (t < n) {
        long len = (long)((0.15 + 0.25 * urand()) * fs);
        double f0a = 100 + 80 * urand(), f0b = 100 + 80 * urand();
        double fm1 = 400 + 600 * urand(), fm2 = 1000 + 1500 * urand();
        int unv = urand() < 0.2;
        for (long i = 0; i < len && t + i < n; i++) {
            double u = (double)i / len;
            double env = 0.5 - 0.5 * cos(6.283185307 * u);
            double v = 0;
            if (!unv) {
                double f0 = f0a + (f0b - f0a) * u;
                ph += 6.283185307 * f0 / fs;
                for (int k = 1; k * f0 < 4000; k++) {
                    double f = k * f0;
                    double w = 1.0 / (1 + pow((f - fm1) / 150, 2)) + 0.6 / (1 + pow((f - fm2) / 250, 2)) + 0.05;
                    v += w * sin(k * ph) / sqrt(k);
                }
            } else {
                double g = grand(); hp = 0.5 * (g - hp); v = hp * 2.0;
            }
            sp.s[t + i] += env * v;
            sp.act[t + i] = env > 0.1;
        }
        t += len + (long)((0.05 + (urand() < 0.3 ? long_pause : 0.15) * urand()) * fs);
    }
    // scale active part to lvl_db RMS
    double e = 0; long na = 0;
    for (long i = 0; i < n; i++) if (sp.act[i]) { e += sp.s[i] * sp.s[i]; na++; }
    double g = 8388608.0 * pow(10, lvl_db / 20) / sqrt(e / na);
    for (long i = 0; i < n; i++) sp.s[i] *= g;
    return sp;
}
static speech_t make_speech(long n, double fs, double lvl_db) { return make_speech_p(n, fs, lvl_db, 0.6); }
static double *make_pink(long n, double lvl_db) {
    double *x = calloc(n, sizeof(double)), b0 = 0, b1 = 0, b2 = 0;
    for (long i = 0; i < n; i++) {
        double w = grand();
        b0 = 0.99765 * b0 + w * 0.0990460; b1 = 0.96300 * b1 + w * 0.2965164; b2 = 0.57000 * b2 + w * 1.0526913;
        x[i] = b0 + b1 + b2 + w * 0.1848;
    }
    double r = dbfs_rms(x, n), g = pow(10, (lvl_db - r) / 20);
    for (long i = 0; i < n; i++) x[i] *= g;
    return x;
}
static double *make_white(long n, double lvl_db) {
    double *x = calloc(n, sizeof(double)), g = 8388608.0 * pow(10, lvl_db / 20);
    for (long i = 0; i < n; i++) x[i] = g * grand();
    return x;
}

/* run the DSP over a stereo double signal; returns output (doubles), n multiple of hop */
static double *run(const double *a, const double *b, long n, double **outr) {
    long h = dsp_hop();
    int32_t *in = malloc(sizeof(int32_t) * 2 * h), *out = malloc(sizeof(int32_t) * 2 * h);
    double *L = calloc(n, sizeof(double)), *R = calloc(n, sizeof(double));
    for (long t = 0; t + h <= n; t += h) {
        for (long i = 0; i < h; i++) {
            double x = a[t + i], y = b[t + i];
            if (x > 8388607) x = 8388607; if (x < -8388608) x = -8388608;
            if (y > 8388607) y = 8388607; if (y < -8388608) y = -8388608;
            in[2 * i] = (int32_t)lrint(x); in[2 * i + 1] = (int32_t)lrint(y);
        }
        dsp_process(in, out);
        for (long i = 0; i < h; i++) { L[t + i] = out[2 * i]; R[t + i] = out[2 * i + 1]; }
    }
    free(in); free(out);
    *outr = R;
    return L;
}

static int fails = 0;
#define CHECK(cond, ...) do { int _ok = (cond); printf("  [%s] ", _ok ? "PASS" : "FAIL"); printf(__VA_ARGS__); printf("\n"); if (!_ok) fails++; } while (0)

static void test_fft(uint32_t n) {
    fft_setup(n);
    double maxerr = 0, maxerr2 = 0, scale = 0;
    float x[NMAX + 2]; double X[NMAX + 2];
    for (uint32_t i = 0; i < n; i++) x[i] = (float)grand();
    float xs[NMAX]; memcpy(xs, x, sizeof(float) * n);
    for (uint32_t k = 0; k <= n / 2; k++) {
        double re = 0, im = 0;
        for (uint32_t i = 0; i < n; i++) { re += xs[i] * cos(6.283185307179586 * k * i / n); im -= xs[i] * sin(6.283185307179586 * k * i / n); }
        X[2 * k] = re; X[2 * k + 1] = im;
        if (fabs(re) > scale) scale = fabs(re);
    }
    { static float ones[NMAX], src[NMAX]; for (uint32_t i = 0; i < n; i++) { ones[i] = 1.0f; src[i] = x[i]; } rfft_win(src, ones, x, n); }
    for (uint32_t k = 0; k <= n / 2; k++) {
        double e = fmax(fabs(x[2 * k] - X[2 * k]), fabs(x[2 * k + 1] - X[2 * k + 1]));
        if (e > maxerr) maxerr = e;
    }
    irfft(x, x, n);
    for (uint32_t i = 0; i < n; i++) if (fabs(x[i] - xs[i]) > maxerr2) maxerr2 = fabs(x[i] - xs[i]);
    CHECK(maxerr / scale < 1e-5 && maxerr2 < 1e-4, "FFT N=%u: rfft vs DFT rel err %.2e, round-trip err %.2e", n, maxerr / scale, maxerr2);
}

int main(void) {
    srand(1);
    printf("FFT\n");
    test_fft(256); test_fft(512);

    long n = (long)(FS * 2);
    dsp_cfg_t off; dsp_cfg_defaults(&off); off.automatch = 0;

    printf("Bypass / exactness\n");
    {
        double *a = make_white(n, -20), *b = make_white(n, -30), *R;
        g_dsp_cfg = off; dsp_init(48000);
        double *L = run(a, b, n, &R); long bad = 0;
        for (long i = 0; i < n; i++) bad += (L[i] != lrint(a[i])) || (R[i] != lrint(b[i]));
        CHECK(bad == 0, "everything off: output identical to input (%ld differing samples)", bad);
        dsp_cfg_t c = off; c.automatch = 1; g_dsp_cfg = c; dsp_init(48000); dsp_match_set(0);
        L = run(a, b, n, &R); bad = 0;
        for (long i = 0; i < n; i++) bad += (L[i] != lrint(a[i])) || (R[i] != lrint(b[i]));
        CHECK(bad == 0, "auto-match on with 0 dB estimate (white noise, never accepted): identical (%ld differing)", bad);
    }

    printf("Latency / alignment (NR at depth 0 = unity gain)\n");
    for (int fs = 48000; fs <= 96000; fs += 48000) {
        dsp_cfg_t c = off; c.nr = 1; c.nr_depth_db = 0; g_dsp_cfg = c; dsp_init(fs);
        long h = dsp_hop(), nn = fs;
        double *a = make_white(nn, -20), *b = make_white(nn, -26), *R;
        double *L = run(a, b, nn, &R);
        double maxe = 0;
        for (long i = h + 2 * h; i < nn; i++) {
            double e1 = fabs(L[i] - lrint(a[i - h])), e2 = fabs(R[i] - lrint(b[i - h]));
            if (e1 > maxe) maxe = e1; if (e2 > maxe) maxe = e2;
        }
        dsp_meter_t m; dsp_meter(&m, true);
        CHECK(maxe <= 2.0 && m.latency == h, "fs %d: L/R = input delayed by %ld frames, max error %.1f LSB (meter says %u)", fs, h, maxe, m.latency);
    }

    printf("Auto-match (B 4 dB hotter, room noise + independent self-noise)\n");
    {
        long nn = (long)(FS * 90);
        speech_t sp = make_speech(nn, FS, -30);
        double *room = make_pink(nn, -62), *sa = make_white(nn, -75), *sb = make_white(nn, -75);
        double *a = malloc(nn * sizeof(double)), *b = malloc(nn * sizeof(double));
        double gB = pow(10, 4.0 / 20);
        for (long i = 0; i < nn; i++) { double s = sp.s[i] + room[i]; a[i] = s + sa[i]; b[i] = gB * s + sb[i]; }
        dsp_cfg_t c = off; c.automatch = 1; g_dsp_cfg = c; dsp_init(48000); dsp_match_set(0);
        long h = dsp_hop(); int32_t in[512], out[512];
        double at[4] = { 2, 10, 30, 90 }; int ai = 0;
        for (long t = 0; t + h <= nn; t += h) {
            for (long i = 0; i < h; i++) { in[2 * i] = (int32_t)lrint(a[t + i]); in[2 * i + 1] = (int32_t)lrint(b[t + i]); }
            dsp_process(in, out);
            if (ai < 4 && t + h >= at[ai] * FS) { printf("    after %2.0f s: estimate %+.2f dB (target -4.00), %u blocks accepted\n", at[ai], dsp_match_get(), (unsigned)s_match_n); ai++; }
        }
        CHECK(fabs(dsp_match_get() + 4.0) < 0.3, "converged to %+.2f dB", dsp_match_get());
        // noise only: estimate must not drift
        float before = dsp_match_get();
        long nn2 = (long)(FS * 30);
        double *a2 = malloc(nn2 * sizeof(double)), *b2 = malloc(nn2 * sizeof(double));
        double *r2 = make_pink(nn2, -62), *w1 = make_white(nn2, -75), *w2 = make_white(nn2, -75);
        for (long i = 0; i < nn2; i++) { a2[i] = r2[i] + w1[i]; b2[i] = gB * r2[i] + w2[i]; }
        double *R; run(a2, b2, nn2, &R);
        CHECK(fabs(dsp_match_get() - before) < 0.3, "30 s of room noise only: estimate moved %+.2f dB", dsp_match_get() - before);
    }

    printf("NR noise-estimate bias (white noise)\n");
    for (int fs = 48000; fs <= 96000; fs += 48000) {
        dsp_cfg_t c = off; c.nr = 1; c.nr_depth_db = 0; c.out_mode = DSP_OUT_MONO; g_dsp_cfg = c; dsp_init(fs);
        float save = g_nr_bias; g_nr_bias = 1.0f;
        long nn = fs * 8; double *a = make_white(nn, -50), *b = make_white(nn, -50), *R;
        double sig2 = 0; for (long i = 0; i < nn; i++) { double m = 0.5 * (a[i] + b[i]); sig2 += m * m; } sig2 /= nn;
        long h = dsp_hop(); int32_t in[512], out[512]; double acc = 0; long cnt = 0;
        for (long t = 0; t + h <= nn; t += h) {
            for (long i = 0; i < h; i++) { in[2 * i] = (int32_t)lrint(a[t + i]); in[2 * i + 1] = (int32_t)lrint(b[t + i]); }
            dsp_process(in, out);
            if (t > 3 * fs) {
                for (uint32_t k = 4; k < h - 4; k++) {
                    float mn = s_minc[k] < s_ringmin[k] ? s_minc[k] : s_ringmin[k];
                    acc += (sig2 * h) / mn; cnt++;   /* expected periodogram = sigma^2 * sum(w^2) = sigma^2 * N/2 */
                }
            }
        }
        (void)R; g_nr_bias = save;
        printf("    fs %d: mean noise power / tracked minimum = %.2f (%.1f dB); firmware uses %.2f\n", fs, acc / cnt, 10 * log10(acc / cnt), g_nr_bias);
    }

    printf("Noise reduction\n");
    for (int fs = 48000; fs <= 96000; fs += 48000) {
        long nn = fs * 20;
        speech_t sp = make_speech(nn, fs, -26);
        double *room = make_pink(nn, fs == 48000 ? -55 : -38), *sa = make_white(nn, -72), *sb = make_white(nn, -72);
        double *a = malloc(nn * sizeof(double)), *b = malloc(nn * sizeof(double));
        double *na = malloc(nn * sizeof(double)), *nb2 = malloc(nn * sizeof(double));
        for (long i = 0; i < nn; i++) { na[i] = room[i] + sa[i]; nb2[i] = room[i] + sb[i]; a[i] = sp.s[i] + na[i]; b[i] = sp.s[i] + nb2[i]; }
        for (int depth = 6; depth <= 18; depth += 6) {
            dsp_cfg_t c = off; c.nr = 1; c.nr_depth_db = depth; c.out_mode = DSP_OUT_MONO;
            long h;
            /* noise only */
            g_dsp_cfg = c; dsp_init(fs); h = dsp_hop();
            double *R, *L = run(na, nb2, nn, &R), ei = 0, eo = 0;
            for (long i = 3 * fs; i < nn - h; i++) { double x = 0.5 * (na[i] + nb2[i]); ei += x * x; eo += L[i + h] * L[i + h]; }
            double nred = 10 * log10(eo / ei);
            /* speech + noise */
            g_dsp_cfg = c; dsp_init(fs);
            L = run(a, b, nn, &R);
            double es = 0, eso = 0, err_in = 0, err_out = 0;
            for (long i = 3 * fs; i < nn - h; i++) {
                if (!sp.act[i]) continue;
                double x = 0.5 * (a[i] + b[i]), y = L[i + h];
                es += sp.s[i] * sp.s[i]; eso += y * y;
                err_in += (x - sp.s[i]) * (x - sp.s[i]); err_out += (y - sp.s[i]) * (y - sp.s[i]);
            }
            double sl = 10 * log10(eso / es), si = 10 * log10(es / err_in), so = 10 * log10(es / err_out);
            printf("    fs %d depth %2d dB: noise-only %+.1f dB | during speech: level %+.1f dB, SNR %.1f -> %.1f dB\n", fs, depth, nred, sl, si, so);
            if (depth == 12) CHECK(nred < -9.6 && nred > -13.0 && sl > -1.0 && so > si - 1.0,
                                   "fs %d depth 12: noise %.1f dB, speech %+.1f dB", fs, nred, sl);
        }
    }

    printf("Gate\n");
    {
        long nn = (long)(FS * 20);
        speech_t sp = make_speech_p(nn, FS, -28, 2.0);
        double *room = make_pink(nn, -64), *sa = make_white(nn, -74), *sb = make_white(nn, -74);
        double *a = malloc(nn * sizeof(double)), *b = malloc(nn * sizeof(double));
        for (long i = 0; i < nn; i++) { a[i] = sp.s[i] + room[i] + sa[i]; b[i] = sp.s[i] + room[i] + sb[i]; }
        dsp_cfg_t c = off; c.gate = 1; c.gate_margin_db = 10; c.gate_range_db = 20; g_dsp_cfg = c; dsp_init(48000);
        long h = dsp_hop();
        double *R, *L = run(a, b, nn, &R);
        double en_in = 0, en_out = 0, es_in = 0, es_out = 0, on_in = 0, on_out = 0;
        // long pauses only (>= 300 ms away from speech) for noise, active for speech
        long last = -100000;
        for (long i = 5 * (long)FS; i < nn - h; i++) {
            if (sp.act[i]) last = i;
            double x = a[i], y = L[i + h];
            if (sp.act[i]) { es_in += x * x; es_out += y * y; }
            else if (i - last > 0.6 * FS) {
                // also require no speech in the next 50 ms
                int soon = 0; for (long k = i; k < i + 2400 && k < nn; k++) if (sp.act[k]) { soon = 1; break; }
                if (!soon) { en_in += x * x; en_out += y * y; }
            }
            // onsets: first 10 ms of each active run
            if (sp.act[i] && !sp.act[i - 1]) for (long k = i; k < i + 480 && k < nn - h; k++) { on_in += a[k] * a[k]; on_out += L[k + h] * L[k + h]; }
        }
        dsp_meter_t m; dsp_meter(&m, true);
        printf("    noise floor tracked at %.1f dBFS (room+self noise RMS %.1f dBFS)\n", m.floor_db, dbfs_rms(room, nn));
        double gn = 10 * log10(en_out / en_in), gs = 10 * log10(es_out / es_in), go = 10 * log10(on_out / on_in);
        CHECK(gn < -15 && gs > -1.0 && go > -2.0, "long pauses %+.1f dB, speech %+.1f dB, first 10 ms of onsets %+.1f dB", gn, gs, go);
    }

    printf("AGC + limiter\n");
    {
        long nn = (long)(FS * 40);
        speech_t sp = make_speech(nn, FS, -45);
        double *room = make_pink(nn, -80), *sa = make_white(nn, -90), *sb = make_white(nn, -90);
        double *a = malloc(nn * sizeof(double)), *b = malloc(nn * sizeof(double));
        long step = (long)(FS * 20);
        for (long i = 0; i < nn; i++) {
            double g = i >= step ? pow(10, 30.0 / 20) : 1.0;   // +30 dB step at 20 s (-15 dBFS speech)
            a[i] = g * sp.s[i] + room[i] + sa[i]; b[i] = g * sp.s[i] + room[i] + sb[i];
        }
        dsp_cfg_t c = off; c.agc = 1; c.agc_target_db = -20; c.agc_max_db = 30; g_dsp_cfg = c; dsp_init(48000);
        long h = dsp_hop();
        double *R, *L = run(a, b, nn, &R);
        double e1 = 0, e2 = 0, pk = 0; long n1 = 0, n2 = 0;
        for (long i = 0; i < nn - h - 16; i++) {
            double y = L[i + h + 16];
            if (fabs(y) > pk) pk = fabs(y);
            if (!sp.act[i]) continue;
            if (i > 12 * FS && i < step) { e1 += y * y; n1++; }
            if (i > step + 8 * FS) { e2 += y * y; n2++; }
        }
        double l1 = 10 * log10(e1 / n1 / (8388608.0 * 8388608.0)), l2 = 10 * log10(e2 / n2 / (8388608.0 * 8388608.0));
        double pkdb = 20 * log10(pk / 8388608.0);
        printf("    speech at -45 dBFS -> %.1f dBFS out; after +30 dB step (-15 dBFS) -> %.1f dBFS out; highest peak %.2f dBFS\n", l1, l2, pkdb);
        CHECK(fabs(l1 + 20) < 3 && fabs(l2 + 20) < 3 && pkdb <= -0.99, "speech held near the -20 dBFS target, peaks never above -1 dBFS");
        // noise only afterwards: the gain must hold, not climb
        dsp_meter_t m; dsp_meter(&m, false); float g_before = m.agc_db;
        long nn3 = (long)(FS * 10); double *z1 = make_pink(nn3, -80), *z2 = make_pink(nn3, -80);
        run(z1, z2, nn3, &R); dsp_meter(&m, false);
        printf("    floor %.1f dBFS at the end\n", m.floor_db);
        CHECK(fabs(m.agc_db - g_before) < 1.0, "10 s of silence after speech: AGC gain %+.1f -> %+.1f dB (holds)", g_before, m.agc_db);
    }

    printf("Everything on, 96 kHz, loud input\n");
    {
        long nn = 96000 * 10;
        speech_t sp = make_speech(nn, 96000, -8);
        double *room = make_pink(nn, -50), *a = malloc(nn * sizeof(double)), *b = malloc(nn * sizeof(double));
        for (long i = 0; i < nn; i++) { a[i] = sp.s[i] * 1.2 + room[i]; b[i] = sp.s[i] * 0.9 + room[i]; }
        dsp_cfg_t c; dsp_cfg_defaults(&c); c.hpf = DSP_HPF_80; c.nr = 1; c.gate = 1; c.agc = 1; g_dsp_cfg = c; dsp_init(96000);
        double *R, *L = run(a, b, nn, &R), pk = 0; int nan = 0;
        for (long i = 0; i < nn; i++) { if (isnan(L[i]) || isnan(R[i])) nan = 1; if (fabs(L[i]) > pk) pk = fabs(L[i]); if (fabs(R[i]) > pk) pk = fabs(R[i]); }
        dsp_meter_t m; dsp_meter(&m, true);
        CHECK(!nan && 20 * log10(pk / 8388608.0) <= -0.99, "no NaN, peak %.2f dBFS, latency %u frames, limiter max %.1f dB", 20 * log10(pk / 8388608.0), m.latency, m.lim_db);
    }

    printf("\n%s (%d failed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
    return fails != 0;
}
