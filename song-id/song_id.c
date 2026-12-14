// song-id: listen to a record player through an I2S MEMS microphone
// (Adafruit ICS-43434 breakout, or an INMP441) on a Pico 2 W, and identify the song with the AudD API over HTTPS.
//
// Core 1 clocks the mic continuously at 32 kHz (the ICS-43434's
// high-performance mode needs 23-51.6 kHz), filters down to 16 kHz, tracks
// the sound level and, on request, records CLIP_SECONDS of 16 kHz mono audio. Core 0 runs Wi-Fi and, when
// the button is pressed (or 'i' typed over USB), uploads the clip as a WAV to api.audd.io and prints the result over USB.
// On a new song it fetches the album cover from Apple (the artwork AudD
// returns, else an iTunes Search lookup) and shows it on a VGA monitor.
//
// Wiring (Adafruit ICS-43434 -> Pico 2 W; INMP441 names in brackets):
//   3V        -> 3V3  (pin 36)    GND        -> GND (pin 38)
//   BCLK [SCK]-> GP6  (pin 9)     LRCL [WS]  -> GP8  (pin 11)
//   DOUT [SD] -> GP7  (pin 10)    SEL  [L/R] -> GND (left channel)
// Identify button: GP12 (pin 16) -> pushbutton -> GND (pin 18). Internal pull-up.
// VGA: GP13/14/15 (pins 17/19/20) -> R, G, B (each through ~270-330 ohm), GP16 (pin 21) -> HSYNC, GP18 (pin 24) -> VSYNC,
//      GND -> VGA pins 5, 6, 7, 8 and 10 (see vga.c).
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "pico/cyw43_arch.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"

#include "lwip/altcp_tcp.h"
#include "lwip/altcp_tls.h"
#include "lwip/dns.h"
#include "mbedtls/platform_time.h"
#include "mbedtls/ssl.h"

#include "anim.h"
#include "apple_root_ca.h"
#include "audd_root_ca.h"
#include "cover.h"
#include "inmp441.pio.h"
#include "vga.h"
#include "wow.h"

// ---- Configuration (credentials come from CMake: see secrets.cmake.example)
#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""          // empty = open network (no password)
#endif
#ifndef AUDD_API_TOKEN
#define AUDD_API_TOKEN "test"     // AudD's public demo token: a few requests a day
#endif
#ifndef CONNECTIVITY_TEST_HOST
#define CONNECTIVITY_TEST_HOST "www.duke.edu"
#endif

#define MIC_SCK_PIN      6        // BCLK: physical pin 9; side-set base
#define MIC_WS_PIN       8        // LRCL: physical pin 11
#define MIC_SD_PIN       7        // DOUT: physical pin 10; remains an input
#define BUTTON_PIN       12       // physical pin 16 -> pushbutton -> GND
#define BUTTON_DEBOUNCE_MS 250
#define MIC_RATE         32000    // I2S frame rate: BCK = 64 * MIC_RATE = 2.048 MHz
#define SAMPLE_RATE      16000    // after 2:1 decimation; what gets uploaded
#define FIR_TAPS         31       // decimation low-pass, odd length
#define CLIP_SECONDS     7
#define CLIP_SAMPLES     (SAMPLE_RATE * CLIP_SECONDS)

// Speed correction. AudD only matches music played at a steady, correct speed, but
// the platter wobbles once per turn and its average speed is a little off. Both the
// average and the place in the turn where a clip starts are unknown, so each clip is
// uploaded with every combination below until AudD finds a match.
#define WOBBLE_PCT       0.75f                          // measured: 0.7-0.8 %
#define TURN_SAMPLES     (SAMPLE_RATE * 60.0f / 45.0f)  // one turn at 45 RPM
static const float SPEED_TRIES_PCT[] = {-0.8f, 0.7f};
static const float PHASE_TRIES_DEG[] = {0, 180, 90, 270, 45, 225, 135, 315};

#define WIFI_MAX_RETRY       5
#define MUSIC_THRESHOLD_DB  (-65.0f)  // RMS dBFS (24-bit full scale) counted as "music"
#define HTTP_TIMEOUT_MS      45000
#define SYS_CLOCK_KHZ        126000   // VGA needs 126 MHz: 5 x 25.2 MHz pixel clock
#define ANIM_FRAME_MS        100      // idle animation: ~10 frames/s
#define COVER_CLEAR_MS       30000    // this long without music: clear the cover

_Static_assert(MIC_WS_PIN == MIC_SCK_PIN + 2, "WS must be two GPIOs after SCK for PIO side-set");
_Static_assert(ATOMIC_INT_LOCK_FREE == 2, "needs lock-free word atomics");

#define AUDD_HOST "api.audd.io"

// ---- Screen while waiting ---------------------------------------------------

static bool cover_on_screen;             // false: the idle animation runs
static char cover_url[384];              // URL of the cover on screen
static anim_mode_t anim_mode = ANIM_IDLE;
static _Atomic float level_db;           // defined with the audio code below

// sleep_ms() that keeps the animation going while no cover is showing.
// Every wait on core 0 goes through here.
static void wait_ms(uint32_t ms) {
    static uint32_t next_frame;
    absolute_time_t until = make_timeout_time_ms(ms);
    while (!time_reached(until)) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (!cover_on_screen && (int32_t)(now - next_frame) >= 0) {
            next_frame = now + ANIM_FRAME_MS;
            // Loudness for the listening ripples: 0 at the music threshold, 1 at +30 dB.
            float loud = (atomic_load(&level_db) - MUSIC_THRESHOLD_DB) / 30.0f;
            loud = loud < 0.0f ? 0.0f : loud > 1.0f ? 1.0f : loud;
            anim_frame(now, anim_mode, loud);
        }
        int64_t left = absolute_time_diff_us(get_absolute_time(), until) / 1000;
        if (left > 5) left = 5;
        if (left > 0) sleep_ms((uint32_t)left);
    }
}

// ---- Audio capture (core 1) ----------------------------------------------

static PIO mic_pio;
static uint mic_sm;

static int16_t clip[CLIP_SAMPLES];
static _Atomic bool capture_request;   // core 0 -> core 1
static _Atomic bool capture_done;      // core 1 -> core 0
static _Atomic float capture_gain;     // 24-bit -> 16-bit scale, chosen by core 0
static _Atomic uint32_t capture_clips; // samples that saturated
static _Atomic float level_db = -150.0f; // RMS of the last 100 ms (declared above)
static _Atomic int32_t peak_1s;        // peak |sample| (24-bit) over ~1 s

static inline int32_t decode_left(uint32_t raw) {
    return (int32_t)(raw << 2) >> 8;   // drop 2 junk bits, sign-extend 24-bit
}

// Low-pass for 2:1 decimation: windowed sinc, cutoff 7 kHz at 32 kHz
// (output Nyquist is 8 kHz), Blackman window (~-74 dB stopband), unity DC gain.
static float fir[FIR_TAPS];

static void fir_init(void) {
    const double fc = 7000.0 / MIC_RATE, mid = (FIR_TAPS - 1) / 2.0;
    double sum = 0.0;
    for (int n = 0; n < FIR_TAPS; ++n) {
        double t = n - mid;
        double sinc = t == 0.0 ? 2.0 * fc : sin(2.0 * M_PI * fc * t) / (M_PI * t);
        double w = 0.42 - 0.5 * cos(2.0 * M_PI * n / (FIR_TAPS - 1))
                        + 0.08 * cos(4.0 * M_PI * n / (FIR_TAPS - 1));
        fir[n] = (float)(sinc * w);
        sum += fir[n];
    }
    for (int n = 0; n < FIR_TAPS; ++n) fir[n] = (float)(fir[n] / sum);
}

static void core1_audio(void) {
    float x1 = 0.0f, y1 = 0.0f;        // DC blocker state
    float hist[FIR_TAPS] = {0};        // FIR history at MIC_RATE, newest at hist[0]
    bool odd = false;
    double sumsq = 0.0;
    int32_t block_peak = 0, peaks[10] = {0};
    int count = 0, pi = 0;
    bool capturing = false;
    uint32_t idx = 0, clips = 0;
    float gain = 1.0f / 256.0f;

    while (true) {
        int32_t s = decode_left(pio_sm_get_blocking(mic_pio, mic_sm));
        (void)pio_sm_get_blocking(mic_pio, mic_sm);  // right slot: L/R is tied low

        float x = (float)s;
        float hp = x - x1 + 0.9975f * y1;          // ~13 Hz high-pass at 32 kHz
        x1 = x; y1 = hp;

        memmove(hist + 1, hist, (FIR_TAPS - 1) * sizeof hist[0]);
        hist[0] = hp;
        odd = !odd;
        if (odd) continue;                         // keep every 2nd output: 16 kHz
        float y = 0.0f;
        for (int n = 0; n < FIR_TAPS; ++n) y += fir[n] * hist[n];

        sumsq += (double)y * y;
        int32_t a = (int32_t)fabsf(y);
        if (a > block_peak) block_peak = a;
        if (++count == SAMPLE_RATE / 10) {         // every 100 ms
            float rms = (float)sqrt(sumsq / count);
            atomic_store(&level_db, 20.0f * log10f(rms / 8388608.0f + 1e-9f));
            peaks[pi] = block_peak; pi = (pi + 1) % 10;
            int32_t p = 0;
            for (int i = 0; i < 10; ++i) if (peaks[i] > p) p = peaks[i];
            atomic_store(&peak_1s, p);
            sumsq = 0.0; count = 0; block_peak = 0;
        }

        if (!capturing && atomic_load(&capture_request)) {
            atomic_store(&capture_request, false);
            gain = atomic_load(&capture_gain);
            capturing = true; idx = 0; clips = 0;
        }
        if (capturing) {
            float v = y * gain;
            if (v > 32767.0f) { v = 32767.0f; ++clips; }
            if (v < -32768.0f) { v = -32768.0f; ++clips; }
            clip[idx++] = (int16_t)lrintf(v);
            if (idx == CLIP_SAMPLES) {
                capturing = false;
                atomic_store(&capture_clips, clips);
                atomic_store(&capture_done, true);
            }
        }
    }
}

static void mic_init(void) {
    uint offset;
    if (!pio_claim_free_sm_and_add_program(&inmp441_rx_program, &mic_pio, &mic_sm, &offset))
        panic("no free PIO state machine for the mic");

    pio_gpio_init(mic_pio, MIC_SCK_PIN);
    pio_gpio_init(mic_pio, MIC_WS_PIN);
    pio_gpio_init(mic_pio, MIC_SD_PIN);
    gpio_pull_down(MIC_SD_PIN);                    // SD tri-states outside its slot
    pio_sm_set_consecutive_pindirs(mic_pio, mic_sm, MIC_SCK_PIN, 1, true);
    pio_sm_set_consecutive_pindirs(mic_pio, mic_sm, MIC_WS_PIN, 1, true);
    pio_sm_set_consecutive_pindirs(mic_pio, mic_sm, MIC_SD_PIN, 1, false);

    pio_sm_config c = inmp441_rx_program_get_default_config(offset);
    sm_config_set_sideset_pins(&c, MIC_SCK_PIN);
    sm_config_set_in_pins(&c, MIC_SD_PIN);
    sm_config_set_in_shift(&c, false, true, 32);   // MSB first, autopush 32
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (MIC_RATE * 128.0f));
    pio_sm_init(mic_pio, mic_sm, offset, &c);      // starts at offset 0: left slot
    pio_sm_set_enabled(mic_pio, mic_sm, true);
}

// Record one clip, scaled so recent peaks land ~6 dB below 16-bit full scale.
// Returns false if it stayed below the music threshold throughout.
static bool record_clip(void) {
    int32_t p = atomic_load(&peak_1s);
    float gain = p > 0 ? 16384.0f / (float)p : 1.0f;
    if (gain > 1.0f) gain = 1.0f;                  // at most 24-bit LSB = 16-bit LSB
    if (gain < 1.0f / 256.0f) gain = 1.0f / 256.0f;
    atomic_store(&capture_gain, gain);
    atomic_store(&capture_done, false);
    atomic_store(&capture_request, true);
    printf("Listening for %d s...\n", CLIP_SECONDS);
    anim_mode = ANIM_LISTEN;
    bool music = false;
    while (!atomic_load(&capture_done)) {
        wait_ms(20);
        if (atomic_load(&level_db) > MUSIC_THRESHOLD_DB) music = true;
    }
    uint32_t clips = atomic_load(&capture_clips);
    if (clips)
        printf("  (%lu samples clipped)\n", (unsigned long)clips);
    return music;
}

// mbedTLS clock (MBEDTLS_PLATFORM_MS_TIME_ALT): milliseconds since boot.
mbedtls_ms_time_t mbedtls_ms_time(void) {
    return (mbedtls_ms_time_t)to_ms_since_boot(get_absolute_time());
}

// ---- Identify button ----------------------------------------------------

static _Atomic bool button_pressed;

// Falling edge = press. Latching in the IRQ catches taps shorter than the
// main loop's 100 ms tick; the time check ignores contact bounce.
static void button_irq(uint gpio, uint32_t events) {
    static uint32_t last_ms;
    (void)events;
    if (gpio != BUTTON_PIN) return;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (now - last_ms < BUTTON_DEBOUNCE_MS) return;
    last_ms = now;
    atomic_store(&button_pressed, true);
}

static void button_init(void) {
    gpio_init(BUTTON_PIN);
    gpio_set_dir(BUTTON_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_PIN);
    gpio_set_irq_enabled_with_callback(BUTTON_PIN, GPIO_IRQ_EDGE_FALL, true, button_irq);
}

// ---- Wi-Fi ---------------------------------------------------------------

static bool wifi_connect(void) {
    uint32_t auth = WIFI_PASSWORD[0] ? CYW43_AUTH_WPA2_AES_PSK : CYW43_AUTH_OPEN;
    const char *pw = WIFI_PASSWORD[0] ? WIFI_PASSWORD : NULL;
    for (int attempt = 1; attempt <= WIFI_MAX_RETRY; ++attempt) {
        printf("Connecting to Wi-Fi \"%s\" (%s), attempt %d/%d...\n", WIFI_SSID,
               pw ? "WPA2" : "open", attempt, WIFI_MAX_RETRY);
        if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, pw, auth, 20000) == 0) {
            printf("Connected, got ip: %s\n",
                   ip4addr_ntoa(netif_ip4_addr(netif_default)));
            return true;
        }
        printf("  connect failed\n");
    }
    return false;
}

static bool wifi_up(void) {
    return cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_UP;
}

// ---- DNS -----------------------------------------------------------------

typedef struct { ip_addr_t addr; volatile int state; } dns_req_t; // 0 wait, 1 ok, -1 fail

static void dns_cb(const char *name, const ip_addr_t *ip, void *arg) {
    (void)name;
    dns_req_t *r = arg;
    if (ip) { r->addr = *ip; r->state = 1; } else { r->state = -1; }
}

static bool resolve(const char *host, ip_addr_t *out) {
    dns_req_t r = {.state = 0};
    cyw43_arch_lwip_begin();
    err_t e = dns_gethostbyname(host, &r.addr, dns_cb, &r);
    cyw43_arch_lwip_end();
    if (e == ERR_OK) { *out = r.addr; return true; }
    if (e != ERR_INPROGRESS) return false;
    absolute_time_t until = make_timeout_time_ms(10000);
    while (r.state == 0 && !time_reached(until))
        wait_ms(10);
    if (r.state != 1) return false;
    *out = r.addr;
    return true;
}

// ---- Connectivity check (stands in for ping: DNS + plain TCP connect) -----

static volatile int probe_state;  // 0 wait, 1 connected, -1 failed

static err_t probe_connected(void *arg, struct altcp_pcb *pcb, err_t err) {
    (void)arg; (void)err;
    probe_state = 1;
    altcp_err(pcb, NULL);                          // abort would otherwise report failure
    altcp_abort(pcb);
    return ERR_ABRT;
}

static void probe_err(void *arg, err_t err) { (void)arg; (void)err; probe_state = -1; }

static void connectivity_check(const char *host) {
    ip_addr_t ip;
    if (!resolve(host, &ip)) {
        printf("Connectivity: DNS lookup of %s failed\n", host);
        return;
    }
    printf("Connectivity: %s is %s, ", host, ipaddr_ntoa(&ip));
    probe_state = 0;
    cyw43_arch_lwip_begin();
    struct altcp_pcb *pcb = altcp_tcp_new_ip_type(IP_GET_TYPE(&ip));
    if (pcb) {
        altcp_err(pcb, probe_err);
        if (altcp_connect(pcb, &ip, 80, probe_connected) != ERR_OK) {
            altcp_abort(pcb);
            probe_state = -1;
        }
    } else {
        probe_state = -1;
    }
    cyw43_arch_lwip_end();
    absolute_time_t until = make_timeout_time_ms(5000);
    while (probe_state == 0 && !time_reached(until))
        wait_ms(10);
    if (probe_state == 0) {                        // timed out: close it ourselves
        cyw43_arch_lwip_begin();
        if (probe_state == 0) { altcp_abort(pcb); }
        cyw43_arch_lwip_end();
    }
    printf("TCP connect %s\n", probe_state == 1 ? "OK" : "FAILED");
}

// ---- HTTPS ---------------------------------------------------------------

#define BOUNDARY "----picosongid7f3a9c"
#define MAX_SEGS 6
#define WRITE_MAX 1024

// One request at a time: the request is sent from a list of segments, and the
// whole response (headers + body) is collected in buf.
typedef struct {
    struct altcp_pcb *pcb;
    const uint8_t *seg[MAX_SEGS];         // NULL = the speed-corrected clip, made as it is sent
    size_t seg_len[MAX_SEGS];
    int nseg, cur;
    size_t off;
    char *buf;
    size_t cap, len;
    bool overflow;
    volatile bool done;
    volatile err_t err;
} http_t;

static http_t http;
static struct altcp_tls_config *tls_config;
static char resp[8192];                   // AudD (with Apple Music data) and iTunes Search responses

static void http_finish(http_t *h, err_t err) {
    if (h->pcb) {
        altcp_arg(h->pcb, NULL);
        altcp_recv(h->pcb, NULL);
        altcp_sent(h->pcb, NULL);
        altcp_err(h->pcb, NULL);
        if (altcp_close(h->pcb) != ERR_OK)
            altcp_abort(h->pcb);
        h->pcb = NULL;
    }
    h->err = err;
    h->done = true;
}

// The speed-corrected clip is too big to store next to the original, so it is
// made one block at a time. Returns the bytes at off; *n = bytes left in the block.
static wow_t correction;

static const uint8_t *corrected_bytes(size_t off, size_t seg_len, size_t *n) {
    static int16_t block[WRITE_MAX / 2];
    size_t start = off - off % sizeof block, len = seg_len - start;
    if (len > sizeof block) len = sizeof block;
    if (off == start)                              // else: rest of the block made last time
        wow_render(&correction, clip, CLIP_SAMPLES, start / 2, len / 2, block);
    *n = start + len - off;
    return (const uint8_t *)block + (off - start);
}

// Send as much of the request as the TLS layer will take now. Each write stays
// below MBEDTLS_SSL_OUT_CONTENT_LEN: the SDK's altcp_tls cannot do partial writes.
static void http_pump(http_t *h) {
    while (h->cur < h->nseg) {
        u16_t room = altcp_sndbuf(h->pcb);
        size_t n = h->seg_len[h->cur] - h->off;
        if (n > WRITE_MAX) n = WRITE_MAX;
        if (room == 0) break;
        const uint8_t *data = h->seg[h->cur]
            ? h->seg[h->cur] + h->off
            : corrected_bytes(h->off, h->seg_len[h->cur], &n);
        if (n > room) n = room;
        err_t e = altcp_write(h->pcb, data, (u16_t)n, TCP_WRITE_FLAG_COPY);
        if (e == ERR_MEM) break;                   // wait for the next sent callback
        if (e != ERR_OK) { http_finish(h, e); return; }
        h->off += n;
        if (h->off == h->seg_len[h->cur]) { h->cur++; h->off = 0; }
    }
    altcp_output(h->pcb);
}

static err_t http_sent(void *arg, struct altcp_pcb *pcb, u16_t len) {
    (void)pcb; (void)len;
    http_pump(arg);
    return ERR_OK;
}

static err_t http_recv(void *arg, struct altcp_pcb *pcb, struct pbuf *p, err_t err) {
    http_t *h = arg;
    if (!p) {                                      // server closed: response complete
        http_finish(h, ERR_OK);
        return ERR_OK;
    }
    if (err == ERR_OK) {
        size_t room = h->cap - 1 - h->len;
        size_t n = p->tot_len < room ? p->tot_len : room;
        if (n < p->tot_len) h->overflow = true;
        pbuf_copy_partial(p, h->buf + h->len, (u16_t)n, 0);
        h->len += n;
        h->buf[h->len] = '\0';
    }
    altcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static err_t http_connected(void *arg, struct altcp_pcb *pcb, err_t err) {
    (void)pcb;
    if (err != ERR_OK) { http_finish(arg, err); return err; }
    http_pump(arg);
    return ERR_OK;
}

static void http_err(void *arg, err_t err) {
    http_t *h = arg;
    h->pcb = NULL;                                 // lwIP already freed it
    h->err = err;
    h->done = true;
}

// Send the request in h->seg[] to host:443 and collect the response in buf.
// The caller fills h->seg/seg_len/nseg first.
static bool https_exchange(const char *host, char *buf, size_t cap) {
    http_t *h = &http;
    ip_addr_t ip;
    if (!resolve(host, &ip)) { printf("DNS lookup of %s failed\n", host); return false; }

    h->cur = 0; h->off = 0;
    h->buf = buf; h->cap = cap; h->len = 0; h->overflow = false;
    h->done = false; h->err = ERR_OK;
    buf[0] = '\0';

    cyw43_arch_lwip_begin();
    h->pcb = altcp_tls_new(tls_config, IP_GET_TYPE(&ip));
    if (!h->pcb) { cyw43_arch_lwip_end(); printf("TLS: out of memory\n"); return false; }
    mbedtls_ssl_set_hostname(altcp_tls_context(h->pcb), host);  // SNI + name check
    altcp_arg(h->pcb, h);
    altcp_recv(h->pcb, http_recv);
    altcp_sent(h->pcb, http_sent);
    altcp_err(h->pcb, http_err);
    err_t e = altcp_connect(h->pcb, &ip, 443, http_connected);
    if (e != ERR_OK) http_finish(h, e);
    cyw43_arch_lwip_end();

    absolute_time_t until = make_timeout_time_ms(HTTP_TIMEOUT_MS);
    while (!h->done && !time_reached(until)) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, (to_ms_since_boot(get_absolute_time()) / 150) & 1);
        wait_ms(10);
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    cyw43_arch_lwip_begin();
    if (!h->done) http_finish(h, ERR_TIMEOUT);
    cyw43_arch_lwip_end();

    if (h->err != ERR_OK) {
        printf("HTTPS request to %s failed (%s)%s\n", host,
               h->err == ERR_TIMEOUT ? "timed out" : lwip_strerr(h->err),
               h->cur == 0 ? ": TLS handshake or certificate check failed?" : "");
        return false;
    }
    if (h->overflow) {
        printf("Response from %s too large (over %u bytes)\n", host, (unsigned)cap);
        return false;
    }
    return true;
}

// The body of the HTTP response in buf, or NULL unless the status is 200.
static const char *http_body(const char *buf, size_t len, size_t *body_len) {
    if (strncmp(buf, "HTTP/1.", 7) || strncmp(buf + 8, " 200", 4)) {
        const char *eol = strchr(buf, '\r');
        printf("HTTP error: %.*s\n", eol ? (int)(eol - buf) : 40, buf);
        return NULL;
    }
    const char *body = strstr(buf, "\r\n\r\n");
    if (!body) return NULL;
    body += 4;
    *body_len = len - (size_t)(body - buf);
    return body;
}

// GET an https:// URL (HTTP/1.0: no chunked encoding). Returns the body.
static const char *https_get(const char *url, char *buf, size_t cap, size_t *body_len) {
    static char host[64], req[512];
    if (strncmp(url, "https://", 8)) { printf("Not an https URL: %s\n", url); return NULL; }
    const char *h = url + 8, *path = strchr(h, '/');
    if (!path || (size_t)(path - h) >= sizeof host) { printf("Bad URL: %s\n", url); return NULL; }
    memcpy(host, h, path - h);
    host[path - h] = '\0';
    int n = snprintf(req, sizeof req,
        "GET %s HTTP/1.0\r\n"
        "Host: %s\r\n"
        "User-Agent: pico-song-id/1.0\r\n"
        "Connection: close\r\n\r\n", path, host);
    if (n >= (int)sizeof req) { printf("URL too long\n"); return NULL; }

    http.seg[0] = (const uint8_t *)req; http.seg_len[0] = n;
    http.nseg = 1;
    if (!https_exchange(host, buf, cap)) return NULL;
    return http_body(buf, http.len, body_len);
}

static void put_le32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void put_le16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }

// POST the clip to AudD, speed-corrected as set in `correction`. Returns true
// with the response in resp. Asks for the Apple Music match too, for its album
// artwork.
static bool audd_identify(void) {
    static char headers[384], pre[512];
    static const char post[] = "\r\n--" BOUNDARY "--\r\n";
    static uint8_t wav[44];
    const uint32_t data_bytes = wow_length(&correction, CLIP_SAMPLES) * 2;

    memcpy(wav, "RIFF", 4); put_le32(wav + 4, 36 + data_bytes); memcpy(wav + 8, "WAVEfmt ", 8);
    put_le32(wav + 16, 16); put_le16(wav + 20, 1); put_le16(wav + 22, 1);
    put_le32(wav + 24, SAMPLE_RATE); put_le32(wav + 28, SAMPLE_RATE * 2);
    put_le16(wav + 32, 2); put_le16(wav + 34, 16);
    memcpy(wav + 36, "data", 4); put_le32(wav + 40, data_bytes);

    int pre_len = snprintf(pre, sizeof pre,
        "--" BOUNDARY "\r\n"
        "Content-Disposition: form-data; name=\"api_token\"\r\n\r\n"
        "%s\r\n"
        "--" BOUNDARY "\r\n"
        "Content-Disposition: form-data; name=\"return\"\r\n\r\n"
        "apple_music\r\n"
        "--" BOUNDARY "\r\n"
        "Content-Disposition: form-data; name=\"file\"; filename=\"clip.wav\"\r\n"
        "Content-Type: audio/wav\r\n\r\n", AUDD_API_TOKEN);
    size_t body_len = pre_len + sizeof wav + data_bytes + (sizeof post - 1);
    int hdr_len = snprintf(headers, sizeof headers,
        "POST / HTTP/1.1\r\n"
        "Host: " AUDD_HOST "\r\n"
        "User-Agent: pico-song-id/1.0\r\n"
        "Content-Type: multipart/form-data; boundary=" BOUNDARY "\r\n"
        "Content-Length: %u\r\n"
        "Connection: close\r\n\r\n", (unsigned)body_len);

    http_t *h = &http;
    h->seg[0] = (const uint8_t *)headers; h->seg_len[0] = hdr_len;
    h->seg[1] = (const uint8_t *)pre;     h->seg_len[1] = pre_len;
    h->seg[2] = wav;                      h->seg_len[2] = sizeof wav;
    h->seg[3] = NULL;                     h->seg_len[3] = data_bytes;  // corrected clip (RP2350 is little-endian)
    h->seg[4] = (const uint8_t *)post;    h->seg_len[4] = sizeof post - 1;
    h->nseg = 5;

    printf("Uploading %u KB to AudD...\n", (unsigned)(body_len / 1024));
    return https_exchange(AUDD_HOST, resp, sizeof resp);
}

// ---- Tiny JSON helpers (AudD's flat response) ------------------------------

static void put_utf8(char **o, char *end, unsigned cp) {
    char b[4]; int n;
    if (cp < 0x80) { b[0] = cp; n = 1; }
    else if (cp < 0x800) { b[0] = 0xC0 | cp >> 6; b[1] = 0x80 | (cp & 0x3F); n = 2; }
    else { b[0] = 0xE0 | cp >> 12; b[1] = 0x80 | ((cp >> 6) & 0x3F); b[2] = 0x80 | (cp & 0x3F); n = 3; }
    for (int i = 0; i < n && *o < end; ++i) *(*o)++ = b[i];
}

// Copy the string value of "key" (first occurrence after `from`) into out.
static bool json_str(const char *from, const char *key, char *out, size_t cap) {
    char pat[32];
    snprintf(pat, sizeof pat, "\"%s\":", key);
    const char *p = strstr(from, pat);
    if (!p) return false;
    p += strlen(pat);
    while (*p == ' ') ++p;
    if (*p != '"') return false;
    ++p;
    char *o = out, *end = out + cap - 1;
    while (*p && *p != '"' && o < end) {
        if (*p == '\\' && p[1]) {
            ++p;
            switch (*p) {
            case 'n': *o++ = ' '; break;
            case 't': *o++ = ' '; break;
            case 'u': {
                unsigned cp = 0;
                for (int i = 1; i <= 4 && p[i]; ++i) {
                    char c = p[i];
                    cp = cp * 16 + (c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10);
                }
                put_utf8(&o, end, cp);
                p += 4;
                break;
            }
            default: *o++ = *p; break;   // \" \\ \/
            }
            ++p;
        } else {
            *o++ = *p++;
        }
    }
    *o = '\0';
    return true;
}

// ---- Album art -------------------------------------------------------------

// Replace the first `from` in s with `to`, in place.
static bool str_replace(char *s, size_t cap, const char *from, const char *to) {
    char *p = strstr(s, from);
    if (!p) return false;
    size_t fl = strlen(from), tl = strlen(to), rest = strlen(p + fl);
    if ((size_t)(p - s) + tl + rest + 1 > cap) return false;
    memmove(p + tl, p + fl, rest + 1);
    memcpy(p, to, tl);
    return true;
}

#define ART_SIZE_STR "480x480"           // = COVER_SIZE: Apple scales to order

// AudD's apple_music.artwork.url is a template: .../{w}x{h}bb.jpg
static bool apple_artwork_url(const char *body, char *out, size_t cap) {
    const char *am = strstr(body, "\"apple_music\":{");
    const char *aw = am ? strstr(am, "\"artwork\":{") : NULL;
    if (!aw || !json_str(aw, "url", out, cap)) { out[0] = '\0'; return false; }
    if (!str_replace(out, cap, "{w}x{h}", ART_SIZE_STR)) { out[0] = '\0'; return false; }
    return true;
}

// Append s to out, percent-encoding anything but letters and digits.
static void url_encode(char *out, size_t cap, const char *s) {
    size_t n = strlen(out);
    for (; *s && n + 4 < cap; ++s) {
        unsigned char c = *s;
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))
            out[n++] = c;
        else
            n += snprintf(out + n, cap - n, "%%%02X", c);
    }
    out[n] = '\0';
}

// Fallback when AudD has no Apple Music match: iTunes Search for the album.
static bool itunes_artwork_url(const char *artist, const char *album, char *out, size_t cap) {
    static char url[400];
    snprintf(url, sizeof url, "https://itunes.apple.com/search?entity=album&limit=1&term=");
    url_encode(url, sizeof url, artist);
    url_encode(url, sizeof url, " ");
    url_encode(url, sizeof url, album);
    printf("Looking up album art on iTunes...\n");
    size_t len;
    const char *body = https_get(url, resp, sizeof resp, &len);
    out[0] = '\0';
    if (!body || !json_str(body, "artworkUrl100", out, cap)) return false;
    if (!str_replace(out, cap, "100x100", ART_SIZE_STR)) { out[0] = '\0'; return false; }
    return true;
}

// Download the JPEG into the clip buffer (free until the next recording) and
// draw it; the end of the clip buffer is the decoder's scratch RAM.
static void show_cover(const char *url) {
    if (cover_on_screen && !strcmp(url, cover_url)) { printf("Same album art as before.\n"); return; }
    printf("Downloading album art...\n");
    size_t len;
    const size_t dl_cap = (sizeof clip - COVER_WORK_BYTES) & ~(size_t)3;
    const char *jpeg = https_get(url, (char *)clip, dl_cap, &len);
    if (!jpeg) return;
    printf("  %u KB\n", (unsigned)(len / 1024));
    cover_on_screen = cover_show((const uint8_t *)jpeg, len, (uint8_t *)clip + dl_cap);
    if (cover_on_screen)
        snprintf(cover_url, sizeof cover_url, "%s", url);
    else
        cover_url[0] = '\0';                      // idle animation takes over again
}

// Back to the waiting animation, and forget the song so its cover comes back
// if it plays again.
static char last_title[128], last_artist[128];
static void clear_cover(void) {
    cover_on_screen = false;
    cover_url[0] = '\0';
    last_title[0] = last_artist[0] = '\0';
}

// Upload the clip with one speed correction after another until AudD knows it.
// Returns the JSON of the match, or NULL: no match, or an error (which stops the
// search, so a used-up quota or lost network is not retried).
static const char *find_match(void) {
    const int tries = count_of(SPEED_TRIES_PCT) * count_of(PHASE_TRIES_DEG);
    int attempt = 0;
    for (size_t s = 0; s < count_of(SPEED_TRIES_PCT); ++s) {
        for (size_t p = 0; p < count_of(PHASE_TRIES_DEG); ++p) {
            correction = (wow_t){SPEED_TRIES_PCT[s], WOBBLE_PCT, PHASE_TRIES_DEG[p], TURN_SAMPLES};
            printf("Try %d/%d (speed %+.1f%%, phase %.0f): ", ++attempt, tries,
                   (double)SPEED_TRIES_PCT[s], (double)PHASE_TRIES_DEG[p]);
            if (!audd_identify())
                return NULL;

            const char *body = strstr(resp, "\r\n\r\n");
            body = body ? body + 4 : resp;
            if (!strstr(body, "\"status\":\"success\"")) {
                char msg[160] = "";
                json_str(body, "error_message", msg, sizeof msg);
                printf("AudD error: %s\n", msg[0] ? msg : body);
                return NULL;
            }
            if (!strstr(body, "\"result\":null"))
                return body;
        }
    }
    printf("No match after %d tries. Press again to record a new clip.\n", tries);
    return NULL;
}

// One identification: record, upload, print, and fetch the cover on a new song.
static void identify_steps(void) {
    if (!record_clip()) {
        printf("No music heard: nothing uploaded.\n");
        return;
    }
    anim_mode = ANIM_IDENTIFY;
    if (!wifi_up() && !wifi_connect())
        return;
    const char *body = find_match();
    if (!body)
        return;
    char title[128] = "", artist[128] = "", album[128] = "", link[96] = "";
    json_str(body, "title", title, sizeof title);
    json_str(body, "artist", artist, sizeof artist);
    json_str(body, "album", album, sizeof album);
    json_str(body, "song_link", link, sizeof link);

    if (strcmp(title, last_title) || strcmp(artist, last_artist)) {
        printf("\n==============================================\n");
        printf("  Now playing: %s\n", title);
        printf("  Artist:      %s\n", artist);
        if (album[0]) printf("  Album:       %s\n", album);
        if (link[0])  printf("  Link:        %s\n", link);
        printf("==============================================\n\n");
        strcpy(last_title, title);
        strcpy(last_artist, artist);

        char art[384] = "";
        if (!apple_artwork_url(body, art, sizeof art))   // before resp is reused
            itunes_artwork_url(artist, album[0] ? album : title, art, sizeof art);
        if (art[0]) show_cover(art);
        else printf("No album art found.\n");
    } else {
        printf("Still playing: %s - %s\n", artist, title);
    }
}

static void identify_now(void) {
    identify_steps();
    anim_mode = ANIM_IDLE;
}

// ---- Main ----------------------------------------------------------------

int main(void) {
    set_sys_clock_khz(SYS_CLOCK_KHZ, true);        // before anything derives clocks from it
    vga_init();                                    // black screen until the first cover
    stdio_init_all();
    wait_ms(2000);                                 // time to open the serial monitor
    printf("\npico song-id: I2S mic + AudD\n");

    if (cyw43_arch_init()) panic("cyw43 init failed");
    cyw43_arch_enable_sta_mode();

    mic_init();                                    // after cyw43, which also uses a PIO
    fir_init();
    multicore_launch_core1(core1_audio);

    if (!WIFI_SSID[0]) {
        printf("WIFI_SSID is not set. Copy secrets.cmake.example to secrets.cmake and rebuild.\n");
        while (true) wait_ms(1000);
    }
    if (!wifi_connect())
        printf("Could not join Wi-Fi; will retry before each identification.\n");
    else
        connectivity_check(CONNECTIVITY_TEST_HOST);

    static const char root_ca[] = AUDD_ROOT_CA APPLE_ROOT_CA;  // AudD + Apple (art)
    tls_config = altcp_tls_create_config_client((const u8_t *)root_ca, sizeof root_ca);
    if (!tls_config) panic("TLS config failed");
    if (!strcmp(AUDD_API_TOKEN, "test"))
        printf("Using AudD's demo token 'test' (limited requests). Set AUDD_API_TOKEN for your own.\n");

    button_init();
    printf("Button on GP14 or key i = identify now, l = toggle level meter\n");

    bool show_level = false;
    uint32_t quiet_ms = 0;
    const uint32_t tick = 100;

    while (true) {
        wait_ms(tick);
        uint32_t now = to_ms_since_boot(get_absolute_time());
        float db = atomic_load(&level_db);
        bool music = db > MUSIC_THRESHOLD_DB;

        quiet_ms = music ? 0 : quiet_ms + tick;
        if (quiet_ms >= COVER_CLEAR_MS && cover_on_screen) {
            clear_cover();
            printf("(no music for %d s: cover cleared)\n", COVER_CLEAR_MS / 1000);
        }

        int c = getchar_timeout_us(0);
        if (c == 'l') show_level = !show_level;
        if (show_level && now % 1000 < tick)
            printf("level %6.1f dBFS %s\n", db, music ? "(music)" : "");

        if (c != 'i' && !atomic_exchange(&button_pressed, false)) continue;

        printf("Identify requested.\n");
        if (c != 'i') clear_cover();               // button: clear the screen, then identify
        identify_now();
        atomic_store(&button_pressed, false);      // ignore presses made while busy
    }
}
