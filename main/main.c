// N20 motor + encoder bring-up for ESP32 (ESP-IDF v5.x)
// Drives the motor through an L293D (PWM on EN, direction on 1A/2A)
// and reads the quadrature encoder with the PCNT peripheral.

#include <stdio.h>
#include <stdlib.h>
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

    // Internal pull-ups in case the encoder outputs are open-drain
    gpio_pullup_en(PIN_ENC_A);
    gpio_pullup_en(PIN_ENC_B);

    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit));
}

static void run_phase(const char *name, int speed, int duration_ms)
{
    ESP_LOGI(TAG, "%s (speed=%d)", name, speed);
    motor_set(speed);
    int last = 0;
    pcnt_unit_get_count(pcnt_unit, &last);
    for (int t = 0; t < duration_ms; t += 50) {
        vTaskDelay(pdMS_TO_TICKS(50));
        int now = 0;
        pcnt_unit_get_count(pcnt_unit, &now);
        // counts per 50 ms -> counts per second
        ESP_LOGI(TAG, "count=%d  rate=%d counts/s", now, (now - last) * 20);

        // Fault 1: motor is on but the encoder isn't counting (skip first 200 ms for spin-up)
        if (t >= 200 && abs(now - last) <= 2) {
            motor_set(0);
            ESP_LOGE(TAG, "FAULT: encoder lost, motor off until reset");
            while (1) vTaskDelay(pdMS_TO_TICKS(1000));
        }
        last = now;
    }
    motor_set(0);
    vTaskDelay(pdMS_TO_TICKS(1000));
}

void app_main(void)
{
    motor_init();
    encoder_init();

    while (1) {
        run_phase("forward 100%", PWM_MAX, 2000);
        run_phase("reverse 100%", -PWM_MAX, 2000);
    }
}