/*
 * Servo PWM output via LEDC.
 * Configure the pin list by overriding PWM_CHANNEL_PINS.
 */
#ifndef PWM_OUT_H
#define PWM_OUT_H

#include <stdint.h>

/* Number of PWM servo outputs. ESP32-C3 has 6 LEDC channels. */
#ifndef PWM_CHANNEL_COUNT
#define PWM_CHANNEL_COUNT 6
#endif

void pwm_out_init(void);
void pwm_out_set_us(uint8_t ch, uint16_t us);
void pwm_out_set_channels(const uint16_t *us, uint8_t n);

#endif /* PWM_OUT_H */
