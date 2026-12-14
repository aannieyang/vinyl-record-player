// Speed model: while recording, the platter ran at
//   1 + s + a * sin(2 pi t / T + phase)     (s = average error, a = wobble)
// times the right speed. Integrating gives the place in the music that clip
// sample t holds:
//   pos(t) = t + s t + a T/(2 pi) * (cos(phase) - cos(2 pi t / T + phase))
// Corrected sample m is the clip at the t where pos(t) = m.
#include "wow.h"

#include <math.h>

#define TWO_PI 6.2831853f

typedef struct { float s, k, w, ph, cos_ph; } model_t;

static model_t model(const wow_t *c) {
    model_t m;
    m.s = c->speed_pct / 100.0f;
    m.w = TWO_PI / c->turn_samples;
    m.k = c->wobble_pct / 100.0f / m.w;
    m.ph = c->phase_deg * (TWO_PI / 360.0f);
    m.cos_ph = cosf(m.ph);
    return m;
}

// t - m for corrected sample m. Working with the (small) difference keeps
// float precision. Each pass shrinks the error by the wobble (< 1 %).
static float shift(const model_t *c, float m) {
    float d = -c->s * m / (1.0f + c->s);
    for (int i = 0; i < 3; ++i)
        d = -(c->s * m + c->k * (c->cos_ph - cosf(c->w * (m + d) + c->ph))) / (1.0f + c->s);
    return d;
}

size_t wow_length(const wow_t *w, size_t n) {
    model_t c = model(w);
    float t = (float)n;
    float extra = c.s * t + c.k * (c.cos_ph - cosf(c.w * t + c.ph));
    return (size_t)((long)n + (long)floorf(extra));
}

void wow_render(const wow_t *w, const int16_t *clip, size_t n,
                size_t first, size_t count, int16_t *out) {
    model_t c = model(w);
    for (size_t i = 0; i < count; ++i) {
        size_t m = first + i;
        float d = shift(&c, (float)m), whole = floorf(d), f = d - whole;
        long j = (long)m + (long)whole;
        float p[4];                        // clip samples j-1 .. j+2, ends repeated
        for (int q = 0; q < 4; ++q) {
            long x = j - 1 + q;
            p[q] = clip[x < 0 ? 0 : x >= (long)n ? (long)n - 1 : x];
        }
        // Catmull-Rom cubic interpolation
        float v = p[1] + 0.5f * f * (p[2] - p[0] + f * (2.0f * p[0] - 5.0f * p[1] + 4.0f * p[2] - p[3]
                                     + f * (3.0f * (p[1] - p[2]) + p[3] - p[0])));
        v = v > 32767.0f ? 32767.0f : v < -32768.0f ? -32768.0f : v;
        out[i] = (int16_t)lrintf(v);
    }
}
