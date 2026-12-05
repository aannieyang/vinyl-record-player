
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "hardware/i2c.h"

// --------------------------------------------------
// Pin configuration
// --------------------------------------------------

// Motor
#define MOTOR_PIN 15
#define ENCODER_A_PIN 16
#define ENCODER_B_PIN 17

// Controls: encoder common and button common connect to GND.
#define ROTARY_ENCODER_A_PIN 10
#define ROTARY_ENCODER_B_PIN 11
#define ROTARY_BUTTON_PIN 12

#define LCD_SDA_PIN 6
#define LCD_SCL_PIN 7
#define LCD_PORT i2c1
#define LCD_ADDR 0x27

#define CONTROL_INTERVAL_US 50000u
#define LCD_INTERVAL_MS 250u
#define ROTARY_EDGES_PER_STEP 4 // Use 2 for encoders with two edges per detent.
#define ROTARY_DIRECTION 1      // Change to -1 to reverse menu navigation.
#define BUTTON_DEBOUNCE_MS 30u
#define SERIAL_BYTES_PER_LOOP 64u

// --------------------------------------------------
// Motor configuration
// --------------------------------------------------

#define PWM_FREQ_HZ 1000

// --------------------------------------------------
// Motor encoder configuration
// --------------------------------------------------

#define ENCODER_PPR 7.0f
#define GEAR_RATIO 298.0f
#define PLATTER_RATIO 1.0f  // Temporary value
#define PULSES_PER_REV (ENCODER_PPR * GEAR_RATIO)

// --------------------------------------------------
// Controller configuration
// --------------------------------------------------
#define ENABLE_GUI 1

#define DEFAULT_KP 0.5f
#define DEFAULT_KI 0.05f

static volatile float KP = DEFAULT_KP;
static volatile float KI = DEFAULT_KI;

static volatile float target_rpm = 100.0f / 3.0f;

#define BASE_PWM_33 61.0f
#define BASE_PWM_45 100.0f // TODO: tune this value?

// --------------------------------------------------
// Global variables
// --------------------------------------------------

static uint slice_num;
static uint16_t pwm_wrap;

static volatile uint32_t a_count = 0;
static volatile uint32_t b_count = 0;

static volatile int32_t rotary_edges = 0;
static volatile uint8_t rotary_previous;
static bool lcd_ok = false;
static bool motor_fault = false;
static uint32_t last_control_us, previous_a_count, last_motion_us;
static float ramp_limit = 0.0f;

// Serial command buffer
static char serial_buffer[64];
static size_t serial_length = 0;

// Playback states
static bool is_playing = false;
static float integral = 0.0f;
static float pwm = 0.0f;
static float actual_rpm = 0.0f;
static bool lcd_dirty = true;

static void set_playback(bool play);

// Use one GPIO snapshot so A and B belong to the same instant.
static uint8_t rotary_read_state(void)
{
    uint32_t pins = gpio_get_all();
    return (((pins >> ROTARY_ENCODER_A_PIN) & 1u) << 1) |
           ((pins >> ROTARY_ENCODER_B_PIN) & 1u);
}

// --------------------------------------------------
// Motor initialization
// --------------------------------------------------

static void motor_init(uint32_t freq_hz)
{
    gpio_set_function(MOTOR_PIN, GPIO_FUNC_PWM);

    slice_num = pwm_gpio_to_slice_num(MOTOR_PIN);

    uint32_t sys_hz = clock_get_hz(clk_sys);

    uint32_t divider =
        sys_hz / (freq_hz * 65535u) + 1;

    pwm_wrap =
        (uint16_t)(sys_hz / (divider * freq_hz) - 1);

    pwm_config cfg = pwm_get_default_config();

    pwm_config_set_clkdiv_int(&cfg, divider);
    pwm_config_set_wrap(&cfg, pwm_wrap);

    pwm_init(slice_num, &cfg, false);

    pwm_set_gpio_level(MOTOR_PIN, 0);
    pwm_set_enabled(slice_num, true);
}

// --------------------------------------------------
// Set motor PWM
// --------------------------------------------------

static void motor_set_speed(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;

    uint32_t level =
        ((uint32_t)percent * (pwm_wrap + 1u)) / 100u;

    pwm_set_gpio_level(MOTOR_PIN, (uint16_t)level);
}

// --------------------------------------------------
// Stop motor
// --------------------------------------------------

static void motor_stop(void)
{
    pwm_set_gpio_level(MOTOR_PIN, 0);
}

// --------------------------------------------------
// Motor encoder interrupt
// --------------------------------------------------

static void encoder_callback(uint gpio, uint32_t events)
{
    // Motor encoder
    if (gpio == ENCODER_A_PIN)
    {
        if (events & GPIO_IRQ_EDGE_RISE)
            a_count++;

        return;
    }

    if (gpio == ENCODER_B_PIN)
    {
        if (events & GPIO_IRQ_EDGE_RISE)
            b_count++;

        return;
    }

    // User rotary encoder
    if (gpio == ROTARY_ENCODER_A_PIN ||
        gpio == ROTARY_ENCODER_B_PIN)
    {
        static const int8_t transition_table[16] = {
             0, -1,  1,  0,
             1,  0,  0, -1,
            -1,  0,  0,  1,
             0,  1, -1,  0
        };

        uint8_t current = rotary_read_state();

        uint8_t index = (rotary_previous << 2) | current;

        rotary_edges += transition_table[index];
        rotary_previous = current;
    }
}

// --------------------------------------------------
// Motor encoder initialization
// --------------------------------------------------

static void encoder_init(void)
{
    gpio_init(ENCODER_A_PIN);
    gpio_init(ENCODER_B_PIN);

    gpio_set_dir(ENCODER_A_PIN, GPIO_IN);
    gpio_set_dir(ENCODER_B_PIN, GPIO_IN);

    gpio_pull_up(ENCODER_A_PIN);
    gpio_pull_up(ENCODER_B_PIN);

    gpio_set_irq_enabled_with_callback(
        ENCODER_A_PIN,
        GPIO_IRQ_EDGE_RISE,
        true,
        encoder_callback
    );

    gpio_set_irq_enabled(
        ENCODER_B_PIN,
        GPIO_IRQ_EDGE_RISE,
        true
    );
}

// --------------------------------------------------
// Process a complete serial command
//
// Commands:
//   KP 0.75
//   KI 0.02
//   SETPOINT 33.33
// --------------------------------------------------

static void process_serial_command(char *line)
{
    char command[16];
    float value;

    if (sscanf(line, "%15s %f", command, &value) != 2)
        return;

    if (!isfinite(value))
        return;

    if (strcmp(command, "KP") == 0)
    {
        if (value >= 0.0f)
        {
            KP = value;
            printf("# KP updated: %.5f\n", (double)KP);
        }
    }
    else if (strcmp(command, "KI") == 0)
    {
        if (value >= 0.0f)
        {
            KI = value;
            printf("# KI updated: %.5f\n", (double)KI);
        }
    }
    else if (strcmp(command, "SETPOINT") == 0)
    {
        if (value == 0.0f || (value >= 30.0f && value <= 45.0f))
        {
            target_rpm = value;
            integral = 0.0f;
            if (value == 0.0f) set_playback(false);
            lcd_dirty = true;
            printf("# Setpoint updated: %.3f RPM\n",
                   (double)target_rpm);
        }
    }
}

// --------------------------------------------------
// Read serial input without blocking
// --------------------------------------------------

static void handle_serial_input(void)
{
    int c;

    // Bound work so a continuous serial stream cannot starve the controls.
    for (unsigned received = 0; received < SERIAL_BYTES_PER_LOOP; received++)
    {
        c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) break;
        if (c == '\r' || c == '\n')
        {
            if (serial_length > 0)
            {
                serial_buffer[serial_length] = '\0';
                process_serial_command(serial_buffer);
                serial_length = 0;
            }
        }
        else if (c == '\b' || c == 127)
        {
            if (serial_length > 0)
                serial_length--;
        }
        else if (serial_length < sizeof(serial_buffer) - 1)
        {
            serial_buffer[serial_length++] = (char)c;
        }
    }
}

// --------------------------------------------------
// Select correct PWM base value based on target RPM
// --------------------------------------------------

static float get_base_pwm(float rpm)
{
    if (rpm > 40.0f)
        return BASE_PWM_45;
    else
        return BASE_PWM_33;
}

// --------------------------------------------------
// Rotary encoder
// --------------------------------------------------

static void rotary_encoder_init(void)
{
    gpio_init(ROTARY_ENCODER_A_PIN);
    gpio_init(ROTARY_ENCODER_B_PIN);
    gpio_init(ROTARY_BUTTON_PIN);

    gpio_set_dir(ROTARY_ENCODER_A_PIN, GPIO_IN);
    gpio_set_dir(ROTARY_ENCODER_B_PIN, GPIO_IN);
    gpio_set_dir(ROTARY_BUTTON_PIN, GPIO_IN);

    gpio_pull_up(ROTARY_ENCODER_A_PIN);
    gpio_pull_up(ROTARY_ENCODER_B_PIN);
    gpio_pull_up(ROTARY_BUTTON_PIN);

    rotary_previous = rotary_read_state();
    gpio_set_irq_enabled(ROTARY_ENCODER_A_PIN,
                         GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    gpio_set_irq_enabled(ROTARY_ENCODER_B_PIN,
                         GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);

}


// --------------------------------------------------
// LCD
// --------------------------------------------------

// Assumes a 16x2 HD44780-compatible LCD with common PCF8574 mapping.
// Verify LCD_ADDR and this mapping against the actual backpack:
// P0=RS, P1=RW, P2=E, P3=backlight, P4..P7=D4..D7.
static bool lcd_write(const uint8_t *bytes, size_t count)
{
    if (!lcd_ok) return false;
    if (i2c_write_timeout_us(LCD_PORT, LCD_ADDR, bytes, count,
                             false, 20000) != (int)count) {
        lcd_ok = false;
        printf("# LCD communication failed\n");
        return false;
    }
    return true;
}

static void lcd_nibble(uint8_t nibble, bool rs)
{
    uint8_t v = (nibble << 4) | 0x08 | (rs ? 1 : 0);
    uint8_t bytes[] = {v, v | 0x04, v};
    lcd_write(bytes, sizeof bytes);
}

static void lcd_byte(uint8_t value, bool rs)
{
    lcd_nibble(value >> 4, rs);
    lcd_nibble(value & 0x0f, rs);
}

static void lcd_init(void)
{
    i2c_init(LCD_PORT, 100000);
    gpio_set_function(LCD_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(LCD_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(LCD_SDA_PIN);
    gpio_pull_up(LCD_SCL_PIN);
    lcd_ok = true;
    sleep_ms(50);
    lcd_nibble(3, false); sleep_ms(5);
    lcd_nibble(3, false); sleep_ms(1);
    lcd_nibble(3, false); sleep_ms(1);
    lcd_nibble(2, false); sleep_ms(1);
    lcd_byte(0x28, false); // 4-bit, two lines
    lcd_byte(0x08, false); // display off
    lcd_byte(0x01, false); sleep_ms(2);
    lcd_byte(0x06, false); // increment cursor
    lcd_byte(0x0c, false); // display on, cursor off
}

static void lcd_line(unsigned row, const char *text)
{
    static char previous[2][17];
    char padded[17];
    if (row >= 2 || !lcd_ok) return;
    snprintf(padded, sizeof padded, "%-16.16s", text);
    if (!lcd_ok || strcmp(previous[row], padded) == 0) return;
    lcd_byte(row ? 0xc0 : 0x80, false);
    // Batch one line into one I2C transaction to reduce overhead.
    uint8_t bytes[96];
    size_t n = 0;
    for (unsigned i = 0; i < 16; i++) {
        uint8_t c = (uint8_t)padded[i];
        uint8_t hi = (c & 0xf0) | 0x09;
        uint8_t lo = (c << 4) | 0x09;
        bytes[n++] = hi; bytes[n++] = hi | 4; bytes[n++] = hi;
        bytes[n++] = lo; bytes[n++] = lo | 4; bytes[n++] = lo;
    }
    if (lcd_write(bytes, n)) memcpy(previous[row], padded, sizeof padded);
}

typedef enum { MENU_PLAYBACK, MENU_SPEED, MENU_STATUS, MENU_COUNT } menu_t;
static menu_t menu = MENU_PLAYBACK;
static bool editing = false;
static bool choice = false;

static void set_playback(bool play)
{
    is_playing = play && target_rpm > 0.0f;
    motor_fault = false;
    integral = 0.0f;
    pwm = 0.0f;
    ramp_limit = 0.0f;
    last_motion_us = time_us_32();
    motor_stop();
    lcd_dirty = true;
}

static void handle_rotary_encoder(void)
{
    uint32_t irq = save_and_disable_interrupts();
    int32_t steps = rotary_edges / ROTARY_EDGES_PER_STEP;
    rotary_edges %= ROTARY_EDGES_PER_STEP;
    restore_interrupts(irq);
    steps *= ROTARY_DIRECTION;
    if (!steps) return;
    if (editing) {
        if (steps % 2) choice = !choice;
    } else {
        int next = ((int)menu + steps) % MENU_COUNT;
        if (next < 0) next += MENU_COUNT;
        menu = (menu_t)next;
    }
    lcd_dirty = true;
}

static void handle_button(void)
{
    static bool raw = true, stable = true;
    static uint32_t changed_ms = 0;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    bool reading = gpio_get(ROTARY_BUTTON_PIN);
    if (reading != raw) { raw = reading; changed_ms = now; }
    if (raw == stable || now - changed_ms < BUTTON_DEBOUNCE_MS) return;
    stable = raw;
    if (stable) return; // act only on press
    if (menu == MENU_STATUS) {
        menu = MENU_PLAYBACK;
    } else if (!editing) {
        choice = menu == MENU_PLAYBACK ? is_playing : target_rpm > 40.0f;
        editing = true;
    } else {
        if (menu == MENU_PLAYBACK) {
            if (choice != is_playing || motor_fault) set_playback(choice);
        } else {
            target_rpm = choice ? 45.0f : 100.0f / 3.0f;
            integral = 0.0f;
        }
        editing = false;
    }
    lcd_dirty = true;
}

static void update_motor_controller(void)
{
    uint32_t now = time_us_32();
    uint32_t elapsed = now - last_control_us;
    if (elapsed < CONTROL_INTERVAL_US) return;
    uint32_t irq = save_and_disable_interrupts();
    uint32_t count = a_count;

    now = time_us_32();
    restore_interrupts(irq);
    elapsed = now - last_control_us;
    last_control_us = now;
    uint32_t pulses = count - previous_a_count;
    previous_a_count = count;
    float dt = elapsed / 1000000.0f;
    actual_rpm = (pulses * 60.0f) / (PULSES_PER_REV * dt) * PLATTER_RATIO;
    if (pulses) last_motion_us = now;

    if (!is_playing) {
        motor_stop();
        integral = pwm = ramp_limit = 0.0f;
    } else if (now - last_motion_us > 3000000u) {
        // Stop if no motor encoder feedback for 3 seconds.
        set_playback(false);
        motor_fault = true;
        editing = false;
        menu = MENU_PLAYBACK;
    } else {
        // Nonblocking ramp: cap duty at a rising limit for first 2 seconds.
        ramp_limit = fminf(100.0f, ramp_limit + 50.0f * dt);
        float error = target_rpm - actual_rpm;
        float candidate = KI > 0.0f ? integral + error * dt : 0.0f;

        if (KI > 0.0f) {
            float limit = 30.0f / KI;
            candidate = fmaxf(-limit, fminf(limit, candidate));
        }

        float base = get_base_pwm(target_rpm);
        float requested = base + KP * error + KI * candidate;

        if (!((requested > ramp_limit && error > 0.0f) ||
              (requested < 0.0f && error < 0.0f))) integral = candidate;
        pwm = fmaxf(0.0f, fminf(ramp_limit, base + KP * error + KI * integral));

        motor_set_speed((int)(pwm + 0.5f));
    }
#if ENABLE_GUI
    // Same telemetry fields as original GUI, now at 20 Hz.
    printf("DATA,%.6f,%.3f,%.3f,%.3f,%.5f,%.5f\n",
           time_us_64() / 1000000.0,
           (double)actual_rpm,
           (double)target_rpm,
           (double)pwm,
           (double)KP,
           (double)KI);
#endif
}

// --------------------------------------------------
// Update LCD
// --------------------------------------------------

static void update_lcd(void)
{
    static uint32_t last_ms;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (!lcd_dirty && now - last_ms < LCD_INTERVAL_MS) return;
    last_ms = now;
    lcd_dirty = false;
    char line1[32], line2[32];
    switch (menu) {
    case MENU_PLAYBACK:
        snprintf(line1, sizeof line1, "%c Playback", editing ? '*' : '>');
        snprintf(line2, sizeof line2, "%s", editing ? (choice ? "Start" : "Stop") :
                 (motor_fault ? "Encoder fault" : (is_playing ? "Playing" : "Stopped")));
        break;
    case MENU_SPEED:
        snprintf(line1, sizeof line1, "%c Speed", editing ? '*' : '>');
        snprintf(line2, sizeof line2, "%.2f RPM", (double)(editing ?
                 (choice ? 45.0f : 100.0f / 3.0f) : target_rpm));
        break;
    default:
        snprintf(line1, sizeof line1, "RPM: %.2f", (double)actual_rpm);
        snprintf(line2, sizeof line2, "%s %.2f", motor_fault ? "FAULT" :
                 (is_playing ? "RUN" : "STOP"), (double)target_rpm);
        break;
    }
    lcd_line(0, line1);
    lcd_line(1, line2);
}

// --------------------------------------------------
// Main
// --------------------------------------------------

int main(void)
{
    stdio_init_all();
    sleep_ms(2000);

    printf("Initializing motor...\n");
    motor_init(PWM_FREQ_HZ);
    motor_stop();
    encoder_init();

    printf("Initializing rotary encoder...\n");
    rotary_encoder_init();

    printf("Initializing LCD...\n");
    lcd_init();

    printf("LCD status: %s\n", lcd_ok ? "OK" : "FAILED");

    previous_a_count = a_count;
    last_control_us = time_us_32();
    last_motion_us = last_control_us;

    while (true)
    {
        handle_rotary_encoder();
        handle_button();

#if ENABLE_GUI
        handle_serial_input();
#endif

        update_motor_controller();
        update_lcd();
        tight_loop_contents();
    }
}
