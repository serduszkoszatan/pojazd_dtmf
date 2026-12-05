#include "dtmf.h"
#include "microphone.h"
#include <math.h>
#include <stdbool.h>
#include "esp_log.h"

#define DTMF_DEBUG            0       /* 1 = logi do strojenia progów */

/* ---- progi do strojenia ---- */
#define DTMF_MIN_RMS          20.0f   /* rms W PAŚMIE 500-2200 Hz (skala int16) */
#define DTMF_MIN_TONE_RATIO   0.15f   /* udział energii dwóch tonów; czysty DTMF ~0.33 */
#define DTMF_DOMINANCE        3.0f    /* najsilniejszy ton w grupie vs drugi (moc) */

/* ---- filtr pasmowy ---- */
#define BP_HP_HZ   500.0f
#define BP_LP_HZ   2200.0f
#define BP_Q       0.7071f

#define PI_F 3.14159265358979f

static const float LOW_F[4]  = { 697.0f, 770.0f, 852.0f, 941.0f };
static const float HIGH_F[4] = { 1209.0f, 1336.0f, 1477.0f, 1633.0f };
static const char KEYS[4][4] = {
    { '1', '2', '3', 'A' },
    { '4', '5', '6', 'B' },
    { '7', '8', '9', 'C' },
    { '*', '0', '#', 'D' },
};

typedef struct { float b0, b1, b2, a1, a2, z1, z2; } biquad_t;

static biquad_t s_hp, s_lp;
static float s_window[DTMF_BLOCK_SIZE];
static float s_coeff_low[4];
static float s_coeff_high[4];
static float s_buf[DTMF_BLOCK_SIZE];

static void biquad_design(biquad_t *f, bool highpass, float fc, float fs, float q)
{
    float w0 = 2.0f * PI_F * fc / fs;
    float cw = cosf(w0);
    float alpha = sinf(w0) / (2.0f * q);
    float a0 = 1.0f + alpha;

    if (highpass) {
        f->b0 =  (1.0f + cw) / 2.0f / a0;
        f->b1 = -(1.0f + cw) / a0;
    } else {
        f->b0 =  (1.0f - cw) / 2.0f / a0;
        f->b1 =  (1.0f - cw) / a0;
    }
    f->b2 = f->b0;
    f->a1 = -2.0f * cw / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->z1 = f->z2 = 0.0f;
}

static inline float biquad_run(biquad_t *f, float x)
{
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

void dtmf_init(void)
{
    for (int i = 0; i < DTMF_BLOCK_SIZE; i++) {
        s_window[i] = 0.5f * (1.0f - cosf(2.0f * PI_F * i / (DTMF_BLOCK_SIZE - 1)));
    }
    for (int i = 0; i < 4; i++) {
        s_coeff_low[i]  = 2.0f * cosf(2.0f * PI_F * LOW_F[i]  / MIC_SAMPLE_RATE);
        s_coeff_high[i] = 2.0f * cosf(2.0f * PI_F * HIGH_F[i] / MIC_SAMPLE_RATE);
    }
    biquad_design(&s_hp, true,  BP_HP_HZ, MIC_SAMPLE_RATE, BP_Q);
    biquad_design(&s_lp, false, BP_LP_HZ, MIC_SAMPLE_RATE, BP_Q);
}

static float goertzel_power(const float *x, size_t n, float coeff)
{
    float s1 = 0.0f, s2 = 0.0f;
    for (size_t i = 0; i < n; i++) {
        float s0 = x[i] + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    return s1 * s1 + s2 * s2 - coeff * s1 * s2;
}

static int pick_dominant(const float p[4], float *best_power)
{
    int best = 0;
    for (int i = 1; i < 4; i++) {
        if (p[i] > p[best]) best = i;
    }
    float second = 0.0f;
    for (int i = 0; i < 4; i++) {
        if (i != best && p[i] > second) second = p[i];
    }
    *best_power = p[best];
    if (p[best] < DTMF_DOMINANCE * second) return -1;
    return best;
}

char dtmf_detect_block(const int16_t *samples, size_t n)
{
    if (n != DTMF_BLOCK_SIZE) return 0;

    /* 1) filtr pasmowy na każdym bloku (stan filtra jest ciągły między blokami) */
    float sq = 0.0f;
    for (size_t i = 0; i < n; i++) {
        float x = samples[i] / 32768.0f;
        x = biquad_run(&s_hp, x);
        x = biquad_run(&s_lp, x);
        s_buf[i] = x;
        sq += x * x;
    }
    float rms = sqrtf(sq / n) * 32768.0f;   /* rms w paśmie, skala int16 */

#if DTMF_DEBUG
    static int dbg = 0;
    bool print = (++dbg % 10 == 0);
#endif

    if (rms < DTMF_MIN_RMS) {
#if DTMF_DEBUG
        if (print) ESP_LOGI("dtmf", "cisza: rms=%.0f", rms);
#endif
        return 0;
    }

    /* 2) okno Hanna + energia w paśmie */
    float energy = 0.0f;
    for (size_t i = 0; i < n; i++) {
        s_buf[i] *= s_window[i];
        energy += s_buf[i] * s_buf[i];
    }

    /* 3) Goertzel dla 8 częstotliwości */
    float p_low[4], p_high[4];
    for (int i = 0; i < 4; i++) {
        p_low[i]  = goertzel_power(s_buf, n, s_coeff_low[i]);
        p_high[i] = goertzel_power(s_buf, n, s_coeff_high[i]);
    }

    float best_low, best_high;
    int r = pick_dominant(p_low, &best_low);
    int c = pick_dominant(p_high, &best_high);
    float ratio = (best_low + best_high) / ((float)n * energy);

#if DTMF_DEBUG
    if (print) ESP_LOGI("dtmf", "rms=%.0f ratio=%.2f r=%d c=%d", rms, ratio, r, c);
#endif

    if (r < 0 || c < 0 || ratio < DTMF_MIN_TONE_RATIO) return 0;
    return KEYS[r][c];
}