#include "pwm_out.h"

#include "driver/ledc.h"
#include "esp_log.h"
#include "hal/ledc_types.h"
#include "soc/gpio_num.h"

#define PWM_MODE LEDC_LOW_SPEED_MODE   /* ESP32-C3 has only low-speed LEDC */
#define PWM_TIMER LEDC_TIMER_0
#define PWM_FREQ_HZ 50                 /* 20 ms servo frame */
#define PWM_RES LEDC_TIMER_14_BIT
#define PWM_MAX_DUTY ((1u << 14) - 1)
#define PWM_PERIOD_US 20000

/* Default servo pins - override with -DPWM_CHANNEL_PINS=... if needed */
#ifndef PWM_CHANNEL_PINS
#define PWM_CHANNEL_PINS \
    { GPIO_NUM_0, GPIO_NUM_1, GPIO_NUM_2, GPIO_NUM_3, GPIO_NUM_4, GPIO_NUM_5 }
#endif

static const char *TAG = "pwm_out";

static const gpio_num_t pwm_pins[PWM_CHANNEL_COUNT] = PWM_CHANNEL_PINS;

void pwm_out_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = PWM_MODE,
        .timer_num = PWM_TIMER,
        .duty_resolution = PWM_RES,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    for (int i = 0; i < PWM_CHANNEL_COUNT; i++) {
        ledc_channel_config_t ch = {
            .gpio_num = pwm_pins[i],
            .speed_mode = PWM_MODE,
            .channel = (ledc_channel_t)(LEDC_CHANNEL_0 + i),
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = PWM_TIMER,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
        ledc_set_duty(PWM_MODE, (ledc_channel_t)(LEDC_CHANNEL_0 + i), 0);
        ledc_update_duty(PWM_MODE, (ledc_channel_t)(LEDC_CHANNEL_0 + i));
    }

    ESP_LOGI(TAG, "LEDC PWM ready: %d channels @ %d Hz", PWM_CHANNEL_COUNT,
             PWM_FREQ_HZ);
}

void pwm_out_set_us(uint8_t ch, uint16_t us)
{
    if (ch >= PWM_CHANNEL_COUNT) return;

    uint32_t duty = ((uint32_t)us * PWM_MAX_DUTY) / PWM_PERIOD_US;
    ledc_set_duty(PWM_MODE, (ledc_channel_t)(LEDC_CHANNEL_0 + ch), duty);
    ledc_update_duty(PWM_MODE, (ledc_channel_t)(LEDC_CHANNEL_0 + ch));
}

void pwm_out_set_channels(const uint16_t *us, uint8_t n)
{
    uint8_t count = (n < PWM_CHANNEL_COUNT) ? n : PWM_CHANNEL_COUNT;
    for (uint8_t i = 0; i < count; i++) {
        pwm_out_set_us(i, us[i]);
    }
}
