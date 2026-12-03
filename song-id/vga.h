// VGA 640x480 @ 60 Hz, 8 colors, from a 4-bit framebuffer (see vga.c).
// Only the middle 480x480 is stored: pixels outside x = 80..559 stay black.
#pragma once
#include <stdint.h>

#define VGA_WIDTH  640
#define VGA_HEIGHT 480

// Color = R | G << 1 | B << 2
enum { VGA_BLACK, VGA_RED, VGA_GREEN, VGA_YELLOW, VGA_BLUE, VGA_MAGENTA, VGA_CYAN, VGA_WHITE };

// Needs clk_sys = 126 MHz (set before calling). Uses one PIO SM, one DMA
// channel and the PWM slices of the two sync pins.
void vga_init(void);
void vga_pixel(int x, int y, uint8_t color);
void vga_fill(int x, int y, int w, int h, uint8_t color);

// Direct access to the stored area (x = 80..559): row y of 480 pixels, two per
// byte, the left pixel in the low nibble.
uint8_t *vga_row(int y);
