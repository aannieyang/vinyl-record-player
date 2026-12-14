// Undo the turntable's speed error in a recorded clip before it is uploaded.
#pragma once
#include <stddef.h>
#include <stdint.h>

typedef struct {
    float speed_pct;    // average platter speed error: -0.8 = 0.8 % slow
    float wobble_pct;   // peak of the once-per-turn speed wobble
    float phase_deg;    // where in the wobble the clip starts
    float turn_samples; // samples per platter turn
} wow_t;

// Number of corrected samples that n clip samples give.
size_t wow_length(const wow_t *w, size_t n);

// Write corrected samples [first, first + count) to out. Keeps no state, so
// any part can be produced again (needed when a network write is retried).
void wow_render(const wow_t *w, const int16_t *clip, size_t n,
                size_t first, size_t count, int16_t *out);
