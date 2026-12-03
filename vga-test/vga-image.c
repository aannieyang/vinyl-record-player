// VGA 640x480 @ 60 Hz, 8 colors, from a framebuffer.
//
// HSYNC and VSYNC come from PWM, the same way as the solid-green test
// (vga-test.c). A PIO state machine shifts out the pixels, fed by a pair of
// DMA channels that stream the framebuffer forever: anything written to
// framebuffer[] shows up on the next frame.
//
// Wiring (each color through a ~270-330 ohm resistor to the VGA connector):
//   GP16 -> red (VGA pin 1)    GP17 -> green (pin 2)    GP18 -> blue (pin 3)
//   GP19 -> HSYNC (pin 13)     GP20 -> VSYNC (pin 14)   GND  -> pins 5-8, 10
//
// To show an album cover: python3 img2vga.py cover.jpg  (rewrites image.h,
// 480x480; it is centered with black bars on the sides)
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"

#include "image.h"
#include "vga.pio.h"

#define RGB_PIN   16              // red; green = 17, blue = 18
#define HSYNC_PIN 19
#define VSYNC_PIN 20

#define WIDTH  640
#define HEIGHT 480
#define FB_BYTES (WIDTH * HEIGHT / 2)  // 4 bits per pixel

// 640x480 @ 60 Hz in pixel clocks (25.2 MHz = 126 MHz / 5)
#define H_TOTAL 800
#define H_SYNC  96
#define V_TOTAL 525
#define V_START 35                     // 2 sync + 33 back porch, counted from vsync start

// Color = R | G << 1 | B << 2
enum { BLACK, RED, GREEN, YELLOW, BLUE, MAGENTA, CYAN, WHITE };

_Static_assert(sizeof image_data == IMAGE_SIZE * IMAGE_SIZE / 2, "image.h must be 480x480 at 4 bpp");
_Static_assert(IMAGE_SIZE <= WIDTH && IMAGE_SIZE <= HEIGHT, "image larger than screen");

static uint8_t framebuffer[FB_BYTES] __attribute__((aligned(4)));
static uint8_t *framebuffer_addr = framebuffer;  // DMA control channel reads this

static PIO pio = pio0;
static uint h_slice;
static volatile uint line;  // current line, 0 = first vsync line

// Two pixels per byte: even x in the low nibble.
static void draw_pixel(int x, int y, uint8_t color) {
    if (x < 0 || x >= WIDTH || y < 0 || y >= HEIGHT) return;
    uint8_t *p = &framebuffer[(y * WIDTH + x) / 2];
    if (x & 1) *p = (*p & 0x0F) | (color << 4);
    else       *p = (*p & 0xF0) | (color & 0x0F);
}

// Runs as each HSYNC pulse starts. On visible lines, tells the pixel SM to draw.
// It has the whole 96-pixel sync pulse (~480 cycles) to get there.
static void __not_in_flash_func(line_irq)(void) {
    pwm_clear_irq(h_slice);
    line = (line + 1) % V_TOTAL;
    if (line >= V_START && line < V_START + HEIGHT)
        pio->irq_force = 1u << 1;
}

static void vga_init(void) {
    // --- Pixels: PIO + DMA
    uint sm = pio_claim_unused_sm(pio, true);
    uint off = pio_add_program(pio, &vga_rgb_program);
    for (uint pin = RGB_PIN; pin < RGB_PIN + 3; ++pin) pio_gpio_init(pio, pin);

    pio_sm_config c = vga_rgb_program_get_default_config(off);
    sm_config_set_out_pins(&c, RGB_PIN, 3);
    sm_config_set_set_pins(&c, RGB_PIN, 3);
    sm_config_set_in_pins(&c, HSYNC_PIN);          // for "wait 1 pin 0"
    sm_config_set_out_shift(&c, true, false, 32);  // shift right; autopull enabled below
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(pio, sm, off, &c);
    pio_sm_set_pins_with_mask(pio, sm, 0, 7u << RGB_PIN);
    pio_sm_set_consecutive_pindirs(pio, sm, RGB_PIN, 3, true);

    // Y = 639 (pixels per line - 1), then empty the OSR so autopull starts fresh.
    pio_sm_put_blocking(pio, sm, WIDTH - 1);
    pio_sm_exec(pio, sm, pio_encode_pull(false, true));
    pio_sm_exec(pio, sm, pio_encode_mov(pio_y, pio_osr));
    pio_sm_exec(pio, sm, pio_encode_out(pio_null, 32));
    hw_set_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPULL_BITS);

    // The data channel sends one frame to the SM, then chains to the control
    // channel, which rewrites the data channel's read address (and so
    // retriggers it) for the next frame.
    int data_ch = dma_claim_unused_channel(true);
    int ctrl_ch = dma_claim_unused_channel(true);

    dma_channel_config dc = dma_channel_get_default_config(data_ch);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, true);
    channel_config_set_write_increment(&dc, false);
    channel_config_set_dreq(&dc, pio_get_dreq(pio, sm, true));
    channel_config_set_chain_to(&dc, ctrl_ch);
    channel_config_set_high_priority(&dc, true);
    dma_channel_configure(data_ch, &dc, &pio->txf[sm], framebuffer, FB_BYTES / 4, false);

    dma_channel_config cc = dma_channel_get_default_config(ctrl_ch);
    channel_config_set_transfer_data_size(&cc, DMA_SIZE_32);
    channel_config_set_read_increment(&cc, false);
    channel_config_set_write_increment(&cc, false);
    dma_channel_configure(ctrl_ch, &cc, &dma_hw->ch[data_ch].al3_read_addr_trig,
                          &framebuffer_addr, 1, false);

    dma_channel_start(data_ch);
    pio_sm_set_enabled(pio, sm, true);  // waits for the first IRQ 1

    // --- Sync: PWM, identical to vga-test.c
    // HSYNC: 31.5 kHz, low for the first 96 counts of each 800
    gpio_set_function(HSYNC_PIN, GPIO_FUNC_PWM);
    h_slice = pwm_gpio_to_slice_num(HSYNC_PIN);
    pwm_set_clkdiv(h_slice, 5.0f);
    pwm_set_wrap(h_slice, H_TOTAL - 1);
    pwm_set_gpio_level(HSYNC_PIN, H_SYNC);
    pwm_set_output_polarity(h_slice, false, true);

    // VSYNC: 60 Hz, low for 2 lines (1600 px = 80 counts at /100)
    gpio_set_function(VSYNC_PIN, GPIO_FUNC_PWM);
    uint v_slice = pwm_gpio_to_slice_num(VSYNC_PIN);
    pwm_set_clkdiv(v_slice, 100.0f);
    pwm_set_wrap(v_slice, H_TOTAL * V_TOTAL / 20 - 1);
    pwm_set_gpio_level(VSYNC_PIN, 2 * H_TOTAL / 20);
    pwm_set_output_polarity(v_slice, true, false);

    // Line interrupt on HSYNC wrap, at top priority so nothing delays it
    pwm_clear_irq(h_slice);
    pwm_set_irq_enabled(h_slice, true);
    irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), line_irq);
    irq_set_priority(PWM_DEFAULT_IRQ_NUM(), 0);
    irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true);

    // Start both in the same cycle so they stay phase-locked
    pwm_set_mask_enabled((1u << h_slice) | (1u << v_slice));
}

int main(void) {
    set_sys_clock_khz(126000, true);  // 5 x 25.2 MHz pixel clock
    stdio_init_all();                 // USB, so picotool can reflash without BOOTSEL

    // Center the square cover: copy it row by row into the (zeroed = black) framebuffer.
    const int x0 = (WIDTH - IMAGE_SIZE) / 2 & ~1;   // even, so rows stay byte-aligned
    const int y0 = (HEIGHT - IMAGE_SIZE) / 2;
    for (int y = 0; y < IMAGE_SIZE; ++y)
        memcpy(&framebuffer[((y0 + y) * WIDTH + x0) / 2],
               &image_data[y * IMAGE_SIZE / 2], IMAGE_SIZE / 2);

    // White border around the screen
    for (int x = 0; x < WIDTH; ++x) { draw_pixel(x, 0, WHITE); draw_pixel(x, HEIGHT - 1, WHITE); }
    for (int y = 0; y < HEIGHT; ++y) { draw_pixel(0, y, WHITE); draw_pixel(WIDTH - 1, y, WHITE); }

    vga_init();

    while (true) tight_loop_contents();
}
