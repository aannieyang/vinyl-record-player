// song-id: listen to a record player through an I2S MEMS microphone
// (Adafruit ICS-43434 breakout, or an INMP441) on a Pico 2 W, and identify the song with the AudD API over HTTPS.
//
// Core 1 clocks the mic continuously at 32 kHz (the ICS-43434's
// high-performance mode needs 23-51.6 kHz), filters down to 16 kHz, tracks
// the sound level and, on request, records CLIP_SECONDS of 16 kHz mono audio. Core 0 runs Wi-Fi, decides when
// to identify (music started after a gap, periodic recheck, or 'i' over USB),
// uploads the clip as a WAV to api.audd.io and prints the result over USB.
//
// Wiring (Adafruit ICS-43434 -> Pico 2 W; INMP441 names in brackets):
//   3V        -> 3V3  (pin 36)    GND        -> GND (pin 38)
//   BCLK [SCK]-> GP10 (pin 14)    LRCL [WS]  -> GP11 (pin 15)
//   DOUT [SD] -> GP12 (pin 16)    SEL  [L/R] -> GND (left channel)
// Identify button: GP14 (pin 19) -> pushbutton -> GND (pin 18). Internal pull-up.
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

#include "audd_root_ca.h"
#include "inmp441.pio.h"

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

#define MIC_SCK_PIN      10       // BCK; WS must be the next pin (side-set pair)
#define MIC_WS_PIN       11
#define MIC_SD_PIN       12
#define BUTTON_PIN       14       // to GND through a pushbutton; press = identify now
#define BUTTON_DEBOUNCE_MS 250
#define MIC_RATE         32000    // I2S frame rate: BCK = 64 * MIC_RATE = 2.048 MHz
#define SAMPLE_RATE      16000    // after 2:1 decimation; what gets uploaded
#define FIR_TAPS         31       // decimation low-pass, odd length
#define CLIP_SECONDS     7
#define CLIP_SAMPLES     (SAMPLE_RATE * CLIP_SECONDS)

#define WIFI_MAX_RETRY       5
#define MUSIC_THRESHOLD_DB  (-65.0f)  // RMS dBFS (24-bit full scale) counted as "music"
#define MUSIC_START_MS       1500     // music must last this long before identifying
#define GAP_MS               2500     // quiet this long = gap between tracks
#define RETRY_NO_MATCH_MS    20000
#define RETRY_ERROR_MS       30000
#define RECHECK_MS           (3 * 60 * 1000)  // re-identify in case a gap was missed
#define HTTP_TIMEOUT_MS      45000

_Static_assert(MIC_WS_PIN == MIC_SCK_PIN + 1, "WS must follow SCK for PIO side-set");
_Static_assert(ATOMIC_INT_LOCK_FREE == 2, "needs lock-free word atomics");

#define AUDD_HOST "api.audd.io"

// ---- Audio capture (core 1) ----------------------------------------------

static PIO mic_pio;
static uint mic_sm;

static int16_t clip[CLIP_SAMPLES];
static _Atomic bool capture_request;   // core 0 -> core 1
static _Atomic bool capture_done;      // core 1 -> core 0
static _Atomic float capture_gain;     // 24-bit -> 16-bit scale, chosen by core 0
static _Atomic uint32_t capture_clips; // samples that saturated
static _Atomic float level_db = -150.0f; // RMS of the last 100 ms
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
    pio_sm_set_consecutive_pindirs(mic_pio, mic_sm, MIC_SCK_PIN, 2, true);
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
static void record_clip(void) {
    int32_t p = atomic_load(&peak_1s);
    float gain = p > 0 ? 16384.0f / (float)p : 1.0f;
    if (gain > 1.0f) gain = 1.0f;                  // at most 24-bit LSB = 16-bit LSB
    if (gain < 1.0f / 256.0f) gain = 1.0f / 256.0f;
    atomic_store(&capture_gain, gain);
    atomic_store(&capture_done, false);
    atomic_store(&capture_request, true);
    printf("Listening for %d s...\n", CLIP_SECONDS);
    while (!atomic_load(&capture_done))
        sleep_ms(20);
    uint32_t clips = atomic_load(&capture_clips);
    if (clips)
        printf("  (%lu samples clipped)\n", (unsigned long)clips);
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
        sleep_ms(10);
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
        sleep_ms(10);
    if (probe_state == 0) {                        // timed out: close it ourselves
        cyw43_arch_lwip_begin();
        if (probe_state == 0) { altcp_abort(pcb); }
        cyw43_arch_lwip_end();
    }
    printf("TCP connect %s\n", probe_state == 1 ? "OK" : "FAILED");
}

// ---- HTTPS upload to AudD --------------------------------------------------

#define BOUNDARY "----picosongid7f3a9c"

typedef struct {
    struct altcp_pcb *pcb;
    const uint8_t *seg[6];
    size_t seg_len[6];
    int nseg, cur;
    size_t off;
    char resp[3072];
    size_t resp_len;
    volatile bool done;
    volatile err_t err;
} http_t;

static http_t http;
static struct altcp_tls_config *tls_config;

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

// Send as much of the request as the TLS layer will take now. Each write stays
// below MBEDTLS_SSL_OUT_CONTENT_LEN: the SDK's altcp_tls cannot do partial writes.
static void http_pump(http_t *h) {
    while (h->cur < h->nseg) {
        u16_t room = altcp_sndbuf(h->pcb);
        size_t n = h->seg_len[h->cur] - h->off;
        if (n > 1024) n = 1024;
        if (n > room) n = room;
        if (n == 0) break;
        err_t e = altcp_write(h->pcb, h->seg[h->cur] + h->off, (u16_t)n,
                              TCP_WRITE_FLAG_COPY);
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
        size_t room = sizeof(h->resp) - 1 - h->resp_len;
        size_t n = p->tot_len < room ? p->tot_len : room;
        pbuf_copy_partial(p, h->resp + h->resp_len, (u16_t)n, 0);
        h->resp_len += n;
        h->resp[h->resp_len] = '\0';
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

static void put_le32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void put_le16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }

// POST the clip to AudD. Returns true with the JSON body in http.resp.
static bool audd_identify(void) {
    static char headers[384], pre[384];
    static const char post[] = "\r\n--" BOUNDARY "--\r\n";
    static uint8_t wav[44];
    const uint32_t data_bytes = CLIP_SAMPLES * 2;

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

    ip_addr_t ip;
    if (!resolve(AUDD_HOST, &ip)) { printf("DNS lookup of " AUDD_HOST " failed\n"); return false; }

    http_t *h = &http;
    memset(h, 0, sizeof *h);
    h->seg[0] = (const uint8_t *)headers; h->seg_len[0] = hdr_len;
    h->seg[1] = (const uint8_t *)pre;     h->seg_len[1] = pre_len;
    h->seg[2] = wav;                      h->seg_len[2] = sizeof wav;
    h->seg[3] = (const uint8_t *)clip;    h->seg_len[3] = data_bytes;  // RP2350 is little-endian
    h->seg[4] = (const uint8_t *)post;    h->seg_len[4] = sizeof post - 1;
    h->nseg = 5;

    cyw43_arch_lwip_begin();
    h->pcb = altcp_tls_new(tls_config, IP_GET_TYPE(&ip));
    if (!h->pcb) { cyw43_arch_lwip_end(); printf("TLS: out of memory\n"); return false; }
    mbedtls_ssl_set_hostname(altcp_tls_context(h->pcb), AUDD_HOST);  // SNI + name check
    altcp_arg(h->pcb, h);
    altcp_recv(h->pcb, http_recv);
    altcp_sent(h->pcb, http_sent);
    altcp_err(h->pcb, http_err);
    err_t e = altcp_connect(h->pcb, &ip, 443, http_connected);
    if (e != ERR_OK) http_finish(h, e);
    cyw43_arch_lwip_end();

    printf("Uploading %u KB to AudD...\n", (unsigned)(body_len / 1024));
    absolute_time_t until = make_timeout_time_ms(HTTP_TIMEOUT_MS);
    while (!h->done && !time_reached(until)) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, (to_ms_since_boot(get_absolute_time()) / 150) & 1);
        sleep_ms(10);
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
    cyw43_arch_lwip_begin();
    if (!h->done) http_finish(h, ERR_TIMEOUT);
    cyw43_arch_lwip_end();

    if (h->err != ERR_OK) {
        printf("HTTPS request failed (lwIP error %d)%s\n", h->err,
               h->cur == 0 ? ": TLS handshake or certificate check failed?" : "");
        return false;
    }
    return true;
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

typedef enum { ID_MATCH, ID_NO_MATCH, ID_ERROR } id_result_t;

static char last_title[128], last_artist[128];

static id_result_t identify_now(void) {
    record_clip();
    if (!wifi_up() && !wifi_connect())
        return ID_ERROR;
    if (!audd_identify())
        return ID_ERROR;

    const char *body = strstr(http.resp, "\r\n\r\n");
    body = body ? body + 4 : http.resp;
    if (!strstr(body, "\"status\":\"success\"")) {
        char msg[160] = "";
        json_str(body, "error_message", msg, sizeof msg);
        printf("AudD error: %s\n", msg[0] ? msg : body);
        return ID_ERROR;
    }
    if (strstr(body, "\"result\":null")) {
        printf("No match.\n");
        return ID_NO_MATCH;
    }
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
    } else {
        printf("Still playing: %s - %s\n", artist, title);
    }
    return ID_MATCH;
}

// ---- Main ----------------------------------------------------------------

int main(void) {
    stdio_init_all();
    sleep_ms(2000);                                // time to open the serial monitor
    printf("\npico song-id: I2S mic + AudD\n");

    if (cyw43_arch_init()) panic("cyw43 init failed");
    cyw43_arch_enable_sta_mode();

    mic_init();                                    // after cyw43, which also uses a PIO
    fir_init();
    multicore_launch_core1(core1_audio);

    if (!WIFI_SSID[0]) {
        printf("WIFI_SSID is not set. Copy secrets.cmake.example to secrets.cmake and rebuild.\n");
        while (true) sleep_ms(1000);
    }
    if (!wifi_connect())
        printf("Could not join Wi-Fi; will retry before each identification.\n");
    else
        connectivity_check(CONNECTIVITY_TEST_HOST);

    static const char root_ca[] = AUDD_ROOT_CA;
    tls_config = altcp_tls_create_config_client((const u8_t *)root_ca, sizeof root_ca);
    if (!tls_config) panic("TLS config failed");
    if (!strcmp(AUDD_API_TOKEN, "test"))
        printf("Using AudD's demo token 'test' (limited requests). Set AUDD_API_TOKEN for your own.\n");

    button_init();
    printf("Button on GP14 or key i = identify now, l = toggle level meter\n");

    bool need_id = true, show_level = false;
    uint32_t music_ms = 0, quiet_ms = 0, last_id = 0, retry_at = 0;
    const uint32_t tick = 100;

    while (true) {
        sleep_ms(tick);
        uint32_t now = to_ms_since_boot(get_absolute_time());
        float db = atomic_load(&level_db);
        bool music = db > MUSIC_THRESHOLD_DB;

        if (music) { music_ms += tick; quiet_ms = 0; }
        else       { quiet_ms += tick; music_ms = 0; }
        if (quiet_ms >= GAP_MS && !need_id) {
            need_id = true;                        // gap: the next track is new
            retry_at = 0;
            printf("(gap detected)\n");
        }

        int c = getchar_timeout_us(0);
        if (c == 'l') show_level = !show_level;
        if (show_level && now % 1000 < tick)
            printf("level %6.1f dBFS %s\n", db, music ? "(music)" : "");

        bool force = c == 'i' || atomic_exchange(&button_pressed, false);
        if (force) printf("Identify requested.\n");
        bool due = music_ms >= MUSIC_START_MS && now >= retry_at &&
                   (need_id || now - last_id >= RECHECK_MS);
        if (!force && !due) continue;

        id_result_t r = identify_now();
        now = to_ms_since_boot(get_absolute_time());
        if (r == ID_MATCH) { need_id = false; last_id = now; retry_at = 0; }
        else retry_at = now + (r == ID_NO_MATCH ? RETRY_NO_MATCH_MS : RETRY_ERROR_MS);
        if (r != ID_MATCH && !need_id) last_id = now;  // failed recheck: wait a full period
        music_ms = 0;
        atomic_store(&button_pressed, false);      // ignore presses made while busy
    }
}
