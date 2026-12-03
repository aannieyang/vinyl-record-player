// JPEG album cover -> 8-color VGA framebuffer.
//
// TJpgDec (tjpgd/) decodes in blocks of 8 or 16 lines, left to right. Each
// full-width band is collected in RGB, then Floyd-Steinberg dithered to the
// 8 VGA colors row by row (errors carry into the next band), the same
// dithering img2vga.py uses. The band (480 x 16 x 3 bytes) lives in scratch
// RAM the caller lends.
#include "cover.h"

#include <stdio.h>
#include <string.h>

#include "tjpgd/tjpgd.h"
#include "vga.h"

#define X0 ((VGA_WIDTH - COVER_SIZE) / 2)
#define BAND_ROWS 16                       // tallest TJpgDec block (4:2:0 MCU)

typedef struct {
    const uint8_t *data;
    size_t len, pos;
    int w, h, ox, oy;                      // decoded size, offset in the cover area
    int band_top;                          // first image row of the band being collected
} cover_t;

static uint8_t (*band)[COVER_SIZE][3];      // [BAND_ROWS], in the caller's scratch RAM
static int16_t err_a[COVER_SIZE + 2][3], err_b[COVER_SIZE + 2][3];  // [x+1]: room for x-1 and x+1
static int16_t (*err_cur)[3], (*err_next)[3];
static uint8_t pool[8192] __attribute__((aligned(4)));  // TJpgDec work area

static size_t jpeg_in(JDEC *jd, uint8_t *buf, size_t n) {
    cover_t *c = jd->device;
    if (n > c->len - c->pos) n = c->len - c->pos;
    if (buf) memcpy(buf, c->data + c->pos, n);
    c->pos += n;
    return n;
}

static void dither_rows(cover_t *c, int rows) {
    for (int r = 0; r < rows; ++r) {
        memset(err_next, 0, sizeof err_a);
        for (int x = 0; x < c->w; ++x) {
            uint8_t color = 0;
            for (int ch = 0; ch < 3; ++ch) {
                int v = band[r][x][ch] + err_cur[x + 1][ch];
                int q = v >= 128 ? 255 : 0;
                if (q) color |= 1u << ch;          // R | G << 1 | B << 2
                int e = v - q;
                err_cur[x + 2][ch]  += e * 7 / 16;
                err_next[x][ch]     += e * 3 / 16;
                err_next[x + 1][ch] += e * 5 / 16;
                err_next[x + 2][ch] += e / 16;
            }
            vga_pixel(X0 + c->ox + x, c->oy + c->band_top + r, color);
        }
        int16_t (*t)[3] = err_cur; err_cur = err_next; err_next = t;
    }
}

static int jpeg_out(JDEC *jd, void *bitmap, JRECT *rect) {
    cover_t *c = jd->device;
    const uint8_t *src = bitmap;
    int bw = rect->right - rect->left + 1;
    for (int y = rect->top; y <= rect->bottom; ++y) {
        int r = y - c->band_top;
        if (r < 0 || r >= BAND_ROWS) return 0;     // unexpected block order
        memcpy(band[r][rect->left], src, bw * 3);
        src += bw * 3;
    }
    if (rect->right == c->w - 1) {                 // band complete
        dither_rows(c, rect->bottom - c->band_top + 1);
        c->band_top = rect->bottom + 1;
    }
    return 1;
}

_Static_assert(COVER_WORK_BYTES == BAND_ROWS * COVER_SIZE * 3, "band size");

bool cover_show(const uint8_t *jpeg, size_t len, void *work) {
    band = work;
    static JDEC jd;
    static cover_t c;
    memset(&c, 0, sizeof c);
    c.data = jpeg; c.len = len;

    JRESULT r = jd_prepare(&jd, jpeg_in, pool, sizeof pool, &c);
    if (r != JDR_OK) {
        printf("Cover: can't read JPEG (TJpgDec error %d%s)\n", r,
               r == JDR_FMT3 ? ": progressive JPEG?" : "");
        return false;
    }
    uint8_t scale = 0;                             // 1/1, 1/2, 1/4, 1/8 to fit
    while (scale < 3 && ((jd.width >> scale) > COVER_SIZE || (jd.height >> scale) > COVER_SIZE))
        ++scale;
    c.w = (jd.width + (1 << scale) - 1) >> scale;
    c.h = (jd.height + (1 << scale) - 1) >> scale;
    if (c.w > COVER_SIZE || c.h > COVER_SIZE) {
        printf("Cover: %ux%u is too large\n", jd.width, jd.height);
        return false;
    }
    c.ox = (COVER_SIZE - c.w) / 2;
    c.oy = (COVER_SIZE - c.h) / 2;

    memset(err_a, 0, sizeof err_a);
    err_cur = err_a; err_next = err_b;
    vga_fill(X0, 0, COVER_SIZE, COVER_SIZE, VGA_BLACK);
    r = jd_decomp(&jd, jpeg_out, scale);
    if (r != JDR_OK) {
        printf("Cover: decode failed (TJpgDec error %d)\n", r);
        return false;
    }
    printf("Cover: %ux%u JPEG drawn at %dx%d\n", jd.width, jd.height, c.w, c.h);
    return true;
}
