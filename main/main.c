// N20 closed-loop position control (PID) for ESP32 (ESP-IDF v5.x)
// Moves to a target, holds it, returns to the start, holds, and repeats.
// Fault 1: driving hard but the encoder isn't counting -> motor off until reset.
// Drives the motor through an L293D (PWM on EN, direction on 1A/2A)
// and reads the quadrature encoder with the PCNT peripheral.

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"

static const char *TAG = "motor";

// ---- Pin map (see wiring table) ----
#define PIN_PWM   GPIO_NUM_25   // L293D pin 1  (EN1,2)
#define PIN_IN1   GPIO_NUM_26   // L293D pin 2  (1A)
#define PIN_IN2   GPIO_NUM_27   // L293D pin 7  (2A)
#define PIN_ENC_A GPIO_NUM_32   // Encoder C1
#define PIN_ENC_B GPIO_NUM_33   // Encoder C2

// ---- PWM config ----
#define PWM_FREQ_HZ   5000      // L293D switches slowly, so keep this low
#define PWM_RES       LEDC_TIMER_10_BIT
#define PWM_MAX       1024

// ---- Motion settings (safe to change) ----
#define COUNTS_PER_REV 4200     // encoder counts per output-shaft turn (measured: ~10 turns in 42000)
#define MOVE_TURNS     10       // how far to go; more turns = longer move
#define HOLD_MS        2000     // time to hold before going back

// ---- PID settings ----
#define KP            0.35f     // power per count of error; more = pushes back harder
#define KI            5.00f     // builds up power if it gets stuck short of the target
#define KD            0.15f     // slows down early; more = less overshoot
#define MIN_DUTY      450       // lowest power used when it needs to move
#define TOLERANCE     40        // must get this close to count as arrived (~3.4 degrees)
#define HOLD_TOLERANCE 60       // once arrived, only correct if pushed past this (~5 degrees)
#define LOOP_MS       10

// ---- Encoder fault settings ----
#define FAULT_DUTY    700       // "driving hard" = above ~70% power
#define FAULT_MS      100       // ...with no counts for this long = fault

static pcnt_unit_handle_t pcnt_unit = NULL;

static void motor_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_IN1) | (1ULL << PIN_IN2),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = PWM_RES,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t ch = {
        .gpio_num = PIN_PWM,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
}

// speed: -PWM_MAX..PWM_MAX (sign = direction)
static void motor_set(int speed)
{
    if (speed > 0) {
        gpio_set_level(PIN_IN1, 1);
        gpio_set_level(PIN_IN2, 0);
    } else if (speed < 0) {
        gpio_set_level(PIN_IN1, 0);
        gpio_set_level(PIN_IN2, 1);
    } else {
        gpio_set_level(PIN_IN1, 0);
        gpio_set_level(PIN_IN2, 0);
    }
    int duty = abs(speed);
    if (duty > PWM_MAX) duty = PWM_MAX;
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));
}

static void encoder_init(void)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = 30000,
        .low_limit = -30000,
        .flags.accum_count = true,   // keep counting past the limits on long moves
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &pcnt_unit));

    pcnt_glitch_filter_config_t filter = { .max_glitch_ns = 1000 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcnt_unit, &filter));

    pcnt_channel_handle_t chan_a = NULL, chan_b = NULL;
    pcnt_chan_config_t a_cfg = { .edge_gpio_num = PIN_ENC_A, .level_gpio_num = PIN_ENC_B };
    pcnt_chan_config_t b_cfg = { .edge_gpio_num = PIN_ENC_B, .level_gpio_num = PIN_ENC_A };
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &a_cfg, &chan_a));
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &b_cfg, &chan_b));

    // Full 4x quadrature decoding
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_a,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_a,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_b,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_b,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    // Needed by accum_count
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(pcnt_unit, 30000));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(pcnt_unit, -30000));

    // Internal pull-ups in case the encoder outputs are open-drain
    gpio_pullup_en(PIN_ENC_A);
    gpio_pullup_en(PIN_ENC_B);

    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit));
}

static int enc_sign = 1;

static int encoder_read(void)
{
    int count = 0;
    ESP_ERROR_CHECK(pcnt_unit_get_count(pcnt_unit, &count));
    return count * enc_sign;
}

static void fault_stop(const char *reason)
{
    motor_set(0);
    ESP_LOGE(TAG, "FAULT: %s, motor off until reset", reason);
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}

// Short nudge: checks the encoder works and which way it counts, then sets home.
static void startup_check(void)
{
    motor_set(PWM_MAX);
    vTaskDelay(pdMS_TO_TICKS(150));
    motor_set(0);
    vTaskDelay(pdMS_TO_TICKS(1000));
    int moved = encoder_read();
    if (abs(moved) < 20) fault_stop("no encoder counts at startup");
    enc_sign = (moved > 0) ? 1 : -1;
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
}

// PID to the target (in counts). Returns after holding it for HOLD_MS without a break.
static void move_and_hold(int target)
{
    const float dt = LOOP_MS / 1000.0f;
    int last = encoder_read();
    int fault_ref = last, fault_ms = 0;
    int held_ms = 0, log_ms = 0;
    float integral = 0;
    bool holding = false;
    TickType_t wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "moving to %d counts", target);
    while (held_ms < HOLD_MS) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_MS));

        // 1. Read
        int pos = encoder_read();
        float speed = (pos - last) / dt;
        last = pos;

        // 2. Compare
        int error = target - pos;

        // 3. Drive
        int out = 0;
        if (abs(error) <= (holding ? HOLD_TOLERANCE : TOLERANCE)) {
            integral = 0;                       // at the target: motor off, keep watching
            held_ms += LOOP_MS;
            if (!holding) ESP_LOGI(TAG, "at target, holding");
            holding = true;
        } else {
            held_ms = 0;                        // pushed away or not there yet
            holding = false;
            if (integral * error < 0) integral = 0;             // passed the target
            if (abs(error) < COUNTS_PER_REV && fabsf(speed) <= 200) {
                integral += KI * error * dt;                    // stuck short of the target
            }
            float u = KP * error + integral - KD * speed;
            if (u * error > 0) out = (int)u + (u > 0 ? MIN_DUTY : -MIN_DUTY);
            // else: fast enough already, so coast (never drive against the motion)
            if (out > PWM_MAX) out = PWM_MAX;
            if (out < -PWM_MAX) out = -PWM_MAX;
        }
        motor_set(out);

        // Fault 1: driving hard but the encoder isn't counting
        if (abs(out) < FAULT_DUTY || abs(pos - fault_ref) > 2) {
            fault_ref = pos;
            fault_ms = 0;
        } else {
            fault_ms += LOOP_MS;
            if (fault_ms >= FAULT_MS) fault_stop("encoder lost");
        }

        log_ms += LOOP_MS;
        if (log_ms >= 200) {
            log_ms = 0;
            ESP_LOGI(TAG, "target=%d  pos=%d  error=%d  power=%d%%",
                     target, pos, error, out * 100 / PWM_MAX);
        }
    }
}

void app_main(void)
{
    motor_init();
    encoder_init();
    startup_check();

    while (1) {
        move_and_hold(MOVE_TURNS * COUNTS_PER_REV);
        move_and_hold(0);
    }
}