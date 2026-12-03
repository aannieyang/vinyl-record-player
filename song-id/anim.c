// Idle animation: a color plasma over the 480x480 cover area.
//
// Each channel is a sine wave travelling in its own direction; the result is
// ordered-dithered (4x4 Bayer) to the 8 VGA colors so it reads as smooth
// gradients. Written straight into the framebuffer, two pixels per byte.
//
//   ANIM_IDLE      slow drift
//   ANIM_LISTEN    faster, and rings ripple out from the center, bending the
//                  colors; their strength follows the music's loudness
//   ANIM_IDENTIFY  slow drift with a white scan line sweeping down
#include "anim.h"

#include <math.h>
#include <stdlib.h>

#include "cover.h"
#include "vga.h"

#define WAVE 512                          // samples per sine period
#define W(i) wave[(i) & (WAVE - 1)]
#define C (COVER_SIZE / 2)

static uint8_t wave[WAVE];
static const uint8_t bayer[4][4] = {      // thresholds 8..248
    {   8, 136,  40, 168 },
    { 200,  72, 232, 104 },
    {  56, 184,  24, 152 },
    { 248, 120, 216,  88 },
};

static inline uint8_t px(uint8_t t, int dr, int dg, int db) {
    return (W(dr) > t) | (W(dg) > t) << 1 | (W(db) > t) << 2;
}

void anim_frame(uint32_t t_ms, anim_mode_t mode, float loudness) {
    if (!wave[WAVE / 4])                  // first call: build the sine table
        for (int i = 0; i < WAVE; ++i)
            wave[i] = (uint8_t)(127.5f + 127.0f * sinf(2.0f * (float)M_PI * i / WAVE));

    // Phase: one full cycle every ~8 s, ~3 s while listening.
    int s = (int)(t_ms / (mode == ANIM_LISTEN ? 6 : 16));
    // Ripples (listening): phase offset up to +-amp, rings moving outward.
    int amp = mode == ANIM_LISTEN ? 30 + (int)(loudness * 170.0f) : 0;
    int ring_t = (int)(t_ms / 3);
    // Scan line (identifying): center row, sweeping down every ~1.8 s.
    int scan = mode == ANIM_IDENTIFY ? (int)(t_ms / 3 % (COVER_SIZE + 80)) - 40 : -1000;

    for (int y = 0; y < COVER_SIZE; ++y) {
        uint8_t *row = vga_row(y);
        const uint8_t *thr = bayer[y & 3];
        // red drifts down-right, green up-right, blue down (different speeds)
        int r = y / 2 + s, g = C - y / 2 - s * 3 / 4, b = y * 3 / 4 + s / 2;
        int dy = abs(y - C);
        int glow = 255 - abs(y - scan) * 8;  // > 0 within 32 rows of the scan line

        for (int x = 0; x < COVER_SIZE; x += 2) {
            uint8_t out[2];
            for (int k = 0; k < 2; ++k) {
                int xx = x + k;
                uint8_t t = thr[xx & 3];
                if (glow > t) { out[k] = VGA_WHITE; continue; }
                int d = 0;
                if (amp) {
                    int dx = abs(xx - C);    // octagonal distance from the center
                    int dist = dx > dy ? dx + dy / 2 : dy + dx / 2;
                    d = ((int)W(dist * 3 - ring_t) - 128) * amp >> 7;
                }
                out[k] = px(t, r + xx / 2 + d, g + xx / 2 - d, b + d / 2);
            }
            row[x / 2] = out[0] | out[1] << 4;
        }
    }
}
