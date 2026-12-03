// VGA 640x480 @ 60 Hz, 8 colors, from a framebuffer.
//
// HSYNC and VSYNC come from PWM. A PIO state machine (vga.pio) shifts out the
// pixels, fed by DMA from the framebuffer; anything written to it shows up on
// the next frame. To save RAM the framebuffer covers only the middle 480x480
// (the album cover); the 80-pixel bars on either side are always black.
//
// Wiring (each color through a ~270-330 ohm resistor):
//   GP16 -> red (VGA pin 1)    GP17 -> green (pin 2)    GP18 -> blue (pin 3)
//   GP19 -> HSYNC (pin 13)     GP20 -> VSYNC (pin 14)
//   GND  -> VGA pins 5, 6, 7, 8 and 10 (6-8 are the color returns: all needed)
#include "vga.h"

#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"

#include "vga.pio.h"

#define RGB_PIN   16              // red; green = 17, blue = 18
#define HSYNC_PIN 19
#define VSYNC_PIN 20

// 640x480 @ 60 Hz in pixel clocks (25.2 MHz = 126 MHz / 5)
#define H_TOTAL 800
#define H_SYNC  96
#define V_TOTAL 525
#define V_START 35                     // 2 sync + 33 back porch, counted from vsync start
#define V_DIV   20                     // VSYNC PWM counts in units of 20 pixels (clkdiv 100)

#define FB_X0    80                            // first stored column
#define FB_W     480                           // stored columns
#define FB_BYTES (FB_W * VGA_HEIGHT / 2)       // 4 bits per pixel

static uint8_t framebuffer[FB_BYTES] __attribute__((aligned(4)));

static PIO pio;
static uint sm, offset, h_slice, v_slice;
static int dma_ch;

void vga_pixel(int x, int y, uint8_t color) {
    x -= FB_X0;
    if (x < 0 || x >= FB_W || y < 0 || y >= VGA_HEIGHT) return;
    uint8_t *p = &framebuffer[(y * FB_W + x) / 2];   // even x in the low nibble
    if (x & 1) *p = (*p & 0x0F) | (color << 4);
    else       *p = (*p & 0xF0) | (color & 0x0F);
}

uint8_t *vga_row(int y) { return &framebuffer[y * (FB_W / 2)]; }

void vga_fill(int x, int y, int w, int h, uint8_t color) {
    for (int j = y; j < y + h; ++j)
        for (int i = x; i < x + w; ++i) vga_pixel(i, j, color);
}

// Put the pixel SM and its DMA at the start of a frame. Called once per frame
// during vertical blanking, so a line missed for any reason (a late interrupt)
// garbles at most one frame instead of shifting the picture for good.
static void __not_in_flash_func(pixels_restart)(void) {
    pio_sm_set_enabled(pio, sm, false);
    dma_channel_abort(dma_ch);
    pio_sm_clear_fifos(pio, sm);
    pio_sm_restart(pio, sm);
    pio_interrupt_clear(pio, 1);
    pio_sm_exec(pio, sm, pio_encode_jmp(offset));
    // Y = pixels per line - 1; then empty the OSR so the first OUT pulls fresh.
    pio_sm_put(pio, sm, FB_W - 1);
    pio_sm_exec(pio, sm, pio_encode_pull(false, true));
    pio_sm_exec(pio, sm, pio_encode_mov(pio_y, pio_osr));
    pio_sm_exec(pio, sm, pio_encode_out(pio_null, 32));
    dma_channel_set_read_addr(dma_ch, framebuffer, true);
    pio_sm_set_enabled(pio, sm, true);
}

// Runs as each HSYNC pulse starts. The line number comes from the VSYNC PWM
// counter, so a late interrupt can't throw the count off.
static void __not_in_flash_func(line_irq)(void) {
    pwm_clear_irq(h_slice);
    uint line = pwm_get_counter(v_slice) / (H_TOTAL / V_DIV);
    if (line >= V_START && line < V_START + VGA_HEIGHT)
        pio->irq_force = 1u << 1;      // draw this line (vga.pio waits on IRQ 1)
    else if (line == 0)
        pixels_restart();
}

void vga_init(void) {
    // --- Pixels: PIO + DMA
    if (!pio_claim_free_sm_and_add_program(&vga_rgb_program, &pio, &sm, &offset))
        panic("no free PIO state machine for VGA");
    for (uint pin = RGB_PIN; pin < RGB_PIN + 3; ++pin) pio_gpio_init(pio, pin);

    pio_sm_config c = vga_rgb_program_get_default_config(offset);
    sm_config_set_out_pins(&c, RGB_PIN, 3);
    sm_config_set_set_pins(&c, RGB_PIN, 3);
    sm_config_set_in_pins(&c, HSYNC_PIN);          // for "wait 1 pin 0"
    sm_config_set_out_shift(&c, true, true, 32);   // shift right, autopull 32
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(pio, sm, offset, &c);
    pio_sm_set_pins_with_mask(pio, sm, 0, 7u << RGB_PIN);
    pio_sm_set_consecutive_pindirs(pio, sm, RGB_PIN, 3, true);

    // One frame per trigger; the line interrupt restarts it every frame.
    dma_ch = dma_claim_unused_channel(true);
    dma_channel_config dc = dma_channel_get_default_config(dma_ch);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, true);
    channel_config_set_write_increment(&dc, false);
    channel_config_set_dreq(&dc, pio_get_dreq(pio, sm, true));
    channel_config_set_high_priority(&dc, true);
    dma_channel_configure(dma_ch, &dc, &pio->txf[sm], framebuffer, FB_BYTES / 4, false);

    // --- Sync: PWM
    // HSYNC: 31.5 kHz, low for the first 96 counts of each 800
    gpio_set_function(HSYNC_PIN, GPIO_FUNC_PWM);
    h_slice = pwm_gpio_to_slice_num(HSYNC_PIN);
    pwm_set_clkdiv(h_slice, 5.0f);
    pwm_set_wrap(h_slice, H_TOTAL - 1);
    pwm_set_gpio_level(HSYNC_PIN, H_SYNC);
    pwm_set_output_polarity(h_slice, false, true);

    // VSYNC: 60 Hz, low for 2 lines
    gpio_set_function(VSYNC_PIN, GPIO_FUNC_PWM);
    v_slice = pwm_gpio_to_slice_num(VSYNC_PIN);
    pwm_set_clkdiv(v_slice, 5.0f * V_DIV);
    pwm_set_wrap(v_slice, H_TOTAL * V_TOTAL / V_DIV - 1);
    pwm_set_gpio_level(VSYNC_PIN, 2 * H_TOTAL / V_DIV);
    pwm_set_output_polarity(v_slice, true, false);

    pixels_restart();                  // armed; draws from the first visible line

    // Line interrupt on HSYNC wrap, at top priority so Wi-Fi can't delay it
    pwm_clear_irq(h_slice);
    pwm_set_irq_enabled(h_slice, true);
    irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), line_irq);
    irq_set_priority(PWM_DEFAULT_IRQ_NUM(), 0);
    irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true);

    // Start both slices in the same cycle so they stay phase-locked
    pwm_set_mask_enabled((1u << h_slice) | (1u << v_slice));
}
