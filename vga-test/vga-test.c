#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/irq.h"

#define RED_PIN   16
#define GREEN_PIN 17
#define BLUE_PIN  18
#define HSYNC_PIN 19
#define VSYNC_PIN 20

// 640x480 @ 60 Hz, in pixel clocks (25.2 MHz = 126 MHz / 5)
#define H_ACTIVE   640
#define H_FRONT    16
#define H_SYNC     96
#define H_BACK     48
#define H_TOTAL    800            // 640 + 16 + 96 + 48
#define H_START    (H_SYNC + H_BACK)  // 144: first visible pixel, counted from hsync start

// Lines, counted from vsync start
#define V_SYNC     2
#define V_BACK     33
#define V_ACTIVE   480
#define V_TOTAL    525
#define V_START    (V_SYNC + V_BACK)  // 35: first visible line

static uint h_slice, g_slice;
static volatile uint line;        // current line, 0 = first vsync line

// Runs at the start of every line (hsync counter wraps). Sets how long green
// stays high on this line: the full visible width, or 0 during vertical blanking.
// The new level latches when the green slice wraps, 144 pixels later, which is
// exactly where this line's visible area begins.
static void __not_in_flash_func(line_irq)(void) {
    pwm_clear_irq(h_slice);
    line = (line + 1) % V_TOTAL;
    bool visible = line >= V_START && line < V_START + V_ACTIVE;
    pwm_set_gpio_level(GREEN_PIN, visible ? H_ACTIVE : 0);
}

int main() {
    // 126 MHz system clock
    set_sys_clock_khz(126000, true);

    // Red and blue off
    gpio_init(RED_PIN);  gpio_set_dir(RED_PIN, GPIO_OUT);  gpio_put(RED_PIN, 0);
    gpio_init(BLUE_PIN); gpio_set_dir(BLUE_PIN, GPIO_OUT); gpio_put(BLUE_PIN, 0);

    // HSYNC: 31.5 kHz, active low
    gpio_set_function(HSYNC_PIN, GPIO_FUNC_PWM);
    h_slice = pwm_gpio_to_slice_num(HSYNC_PIN);
    pwm_set_clkdiv(h_slice, 5.0f);
    pwm_set_wrap(h_slice, H_TOTAL - 1);
    pwm_set_gpio_level(HSYNC_PIN, H_SYNC);
    pwm_set_output_polarity(h_slice, false, true);

    // GREEN: same period as HSYNC, phase-shifted so its counter hits 0 at the
    // first visible pixel. High for H_ACTIVE counts, low through the blanking.
    gpio_set_function(GREEN_PIN, GPIO_FUNC_PWM);
    g_slice = pwm_gpio_to_slice_num(GREEN_PIN);
    pwm_set_clkdiv(g_slice, 5.0f);
    pwm_set_wrap(g_slice, H_TOTAL - 1);
    pwm_set_counter(g_slice, H_TOTAL - H_START);
    pwm_set_gpio_level(GREEN_PIN, 0);  // line 0 is vsync: blank

    // VSYNC: 60 Hz, active low (2 lines = 1600 px = 80 counts at /100)
    gpio_set_function(VSYNC_PIN, GPIO_FUNC_PWM);
    uint v = pwm_gpio_to_slice_num(VSYNC_PIN);
    pwm_set_clkdiv(v, 100.0f);
    pwm_set_wrap(v, 20999);
    pwm_set_gpio_level(VSYNC_PIN, 80);
    pwm_set_output_polarity(v, true, false);

    // Line interrupt on HSYNC wrap
    pwm_clear_irq(h_slice);
    pwm_set_irq_enabled(h_slice, true);
    irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), line_irq);
    irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true);

    // Start all three in the same cycle so they stay phase-locked
    pwm_set_mask_enabled((1u << h_slice) | (1u << g_slice) | (1u << v));

    while (true) {
        tight_loop_contents();
    }
}
