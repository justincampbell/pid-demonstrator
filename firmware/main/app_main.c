/*
 * PID Demonstrator for Seeed Studio XIAO ESP32C3
 *
 * Wiring:
 *   GPIO2 (A0/D0) — Kp potentiometer (wiper)
 *   GPIO3 (A1/D1) — Ki potentiometer (wiper)
 *   GPIO4 (A2/D2) — Kd potentiometer (wiper)
 *   GPIO5 (A3/D3) — Setpoint potentiometer (wiper)
 *   GPIO6 (D4)    — Servo signal wire
 *   3.3V           — All pot high sides
 *   GND            — All pot low sides, servo GND
 *   5V (USB)       — Servo power (red wire)
 *
 * The system simulates a first-order plant with lag so you can
 * observe the effect of tuning P, I, and D gains in real time.
 * The servo displays the simulated plant position.
 */

#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "pid-demo";

/* ── Pin assignments ─────────────────────────────────────────── */
#define POT_KP_CHAN     ADC_CHANNEL_2   /* GPIO2 */
#define POT_KI_CHAN     ADC_CHANNEL_3   /* GPIO3 */
#define POT_KD_CHAN     ADC_CHANNEL_4   /* GPIO4 */
#define POT_SP_CHAN     ADC_CHANNEL_0   /* GPIO5 — ADC2 channel 0 */
#define SERVO_GPIO      6

/* ── Servo PWM settings ──────────────────────────────────────── */
#define SERVO_FREQ_HZ       50
#define SERVO_RESOLUTION    LEDC_TIMER_14_BIT   /* 16384 steps */
#define SERVO_MAX_DUTY      ((1 << 14) - 1)     /* 16383 */
#define SERVO_MIN_US        500                 /* 0 degrees */
#define SERVO_MAX_US        2500                /* 180 degrees */
#define SERVO_PERIOD_US     (1000000 / SERVO_FREQ_HZ)  /* 20000 */

/* ── PID settings ────────────────────────────────────────────── */
#define PID_DT_MS           20          /* control loop period */
#define PID_DT              (PID_DT_MS / 1000.0f)

/* Pot-to-gain scaling: full pot rotation maps to these max values */
#define KP_MAX  10.0f
#define KI_MAX  20.0f
#define KD_MAX   2.0f

/* Simulated plant: first-order lag with time constant TAU */
#define PLANT_TAU  0.3f    /* seconds — larger = more sluggish */

/* ── Globals ─────────────────────────────────────────────────── */
static adc_oneshot_unit_handle_t adc1_handle;
static adc_oneshot_unit_handle_t adc2_handle;

/* ── Helpers ─────────────────────────────────────────────────── */

/* Convert angle (0-180) to LEDC duty value */
static uint32_t angle_to_duty(float angle)
{
    if (angle < 0.0f) angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;
    float pulse_us = SERVO_MIN_US + (angle / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
    return (uint32_t)((pulse_us / SERVO_PERIOD_US) * SERVO_MAX_DUTY);
}

/* Read a pot and return 0.0–1.0 (averaged over a few samples) */
static float read_pot(adc_oneshot_unit_handle_t handle, adc_channel_t chan)
{
    int raw = 0;
    int sum = 0;
    const int samples = 4;
    for (int i = 0; i < samples; i++) {
        adc_oneshot_read(handle, chan, &raw);
        sum += raw;
    }
    return (float)sum / (samples * 4095.0f);
}

/* ── Init ────────────────────────────────────────────────────── */

static void init_adc(void)
{
    /* ADC1: Kp, Ki, Kd pots (GPIO2, 3, 4) */
    adc_oneshot_unit_init_cfg_t adc1_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc1_cfg, &adc1_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, POT_KP_CHAN, &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, POT_KI_CHAN, &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, POT_KD_CHAN, &chan_cfg));

    /* ADC2: Setpoint pot (GPIO5) */
    adc_oneshot_unit_init_cfg_t adc2_cfg = {
        .unit_id = ADC_UNIT_2,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc2_cfg, &adc2_handle));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc2_handle, POT_SP_CHAN, &chan_cfg));
}

static void init_servo(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = SERVO_RESOLUTION,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .gpio_num   = SERVO_GPIO,
        .duty       = angle_to_duty(90.0f),
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
}

static void set_servo_angle(float angle)
{
    uint32_t duty = angle_to_duty(angle);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

/* ── Main ────────────────────────────────────────────────────── */

void app_main(void)
{
    init_adc();
    init_servo();

    ESP_LOGI(TAG, "PID Demonstrator started");
    ESP_LOGI(TAG, "Pots: Kp=GPIO2, Ki=GPIO3, Kd=GPIO4, Setpoint=GPIO5");
    ESP_LOGI(TAG, "Servo: GPIO6");
    ESP_LOGI(TAG, "Plant time constant: %.2f s", PLANT_TAU);

    /* PID state */
    float integral   = 0.0f;
    float prev_error = 0.0f;

    /* Simulated plant state (angle in degrees) */
    float plant_pos  = 90.0f;

    int print_div = 0;

    while (1) {
        /* Read pots */
        float kp = read_pot(adc1_handle, POT_KP_CHAN) * KP_MAX;
        float ki = read_pot(adc1_handle, POT_KI_CHAN) * KI_MAX;
        float kd = read_pot(adc1_handle, POT_KD_CHAN) * KD_MAX;
        float setpoint = read_pot(adc2_handle, POT_SP_CHAN) * 180.0f;

        /* PID error */
        float error = setpoint - plant_pos;

        /* Integral with anti-windup clamp */
        integral += error * PID_DT;
        if (integral >  180.0f) integral =  180.0f;
        if (integral < -180.0f) integral = -180.0f;

        /* Derivative */
        float derivative = (error - prev_error) / PID_DT;
        prev_error = error;

        /* PID output (desired force/acceleration applied to plant) */
        float output = kp * error + ki * integral + kd * derivative;

        /* Simulate first-order plant: plant moves toward output position
         * with time constant TAU.
         * dx/dt = (u - x) / TAU  →  x += (u - x) * dt / TAU
         * where u = plant_pos + output (force drives position change)
         */
        float target = plant_pos + output;
        if (target < 0.0f) target = 0.0f;
        if (target > 180.0f) target = 180.0f;

        float alpha = PID_DT / (PID_DT + PLANT_TAU);
        plant_pos += alpha * (target - plant_pos);

        /* Clamp plant position */
        if (plant_pos < 0.0f) plant_pos = 0.0f;
        if (plant_pos > 180.0f) plant_pos = 180.0f;

        /* Drive servo to show plant position */
        set_servo_angle(plant_pos);

        /* Print status every ~500ms */
        if (++print_div >= (500 / PID_DT_MS)) {
            print_div = 0;
            printf("SP:%6.1f  PV:%6.1f  err:%6.1f | Kp:%.2f Ki:%.2f Kd:%.2f | out:%7.1f\n",
                   setpoint, plant_pos, error, kp, ki, kd, output);
        }

        vTaskDelay(pdMS_TO_TICKS(PID_DT_MS));
    }
}
