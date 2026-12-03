#include "pwm.h"

void led_init() {
    DDRD |= (1 << LED_PIN_LEFT) | (1 << LED_PIN_UP) | (1 << LED_PIN_DOWN); // PD3, PD5, PD6
    DDRB |= (1 << LED_PIN_RIGHT); // PB2
}


void pwm_init(){
    // Timer 0 -> PD6 (OC0A), PD5 (OC0B): Fast PWM, 31 kHz
    TCCR0A |= (1 << WGM01) | (1 << WGM00);   // Fast PWM
    TCCR0A |= (1 << COM0A1) | (1 << COM0B1); // Non-inverting
    OCR0A = 0;
    OCR0B = 0;
    TCCR0B |= (1 << CS00);                   // Prescaler = 1

    // Timer 1 -> PB2 (OC1B): Fast PWM 8-bit, 31 kHz
    TCCR1A |= (1 << WGM10);
    TCCR1B |= (1 << WGM12);                  // Fast PWM 8-bit
    TCCR1A |= (1 << COM1B1);                 // Non-inverting
    OCR1B = 0;
    TCCR1B |= (1 << CS10);                   // Prescaler = 1

    // Timer 2 -> PD3 (OC2B): Fast PWM, 31 kHz
    TCCR2A |= (1 << WGM21) | (1 << WGM20);   // Fast PWM
    TCCR2A |= (1 << COM2B1);                 // Non-inverting
    OCR2B = 0;
    TCCR2B |= (1 << CS20);                   // Prescaler = 1
}


void pwm_set(uint8_t led_pin, uint8_t value) {
    switch (led_pin) {
        case LED_PIN_LEFT:
            OCR0A = value; // PD6
            break;
        case LED_PIN_UP:
            OCR0B = value; // PD5
            break;
        case LED_PIN_RIGHT:
            OCR1B = value; // PB2
            break;
        case LED_PIN_DOWN:
            OCR2B = value; // PD3
            break;
        default:
            break;
    }
}

void pwm_control_axis(uint8_t pin1, uint8_t pin2, int16_t value, uint8_t pwm_value, uint8_t threshold, uint8_t *is_active){
  if(value > threshold){
    pwm_set(pin1, pwm_value);
    pwm_set(pin2, 0);
    *is_active = 1;
  }
  else if(value < -threshold){
    pwm_set(pin1, 0);
    pwm_set(pin2, pwm_value);
    *is_active = 1;
  }
  else{
    pwm_set(pin1, 0);
    pwm_set(pin2, 0);
    *is_active = *is_active ? 1 : 0;
  }
}

int16_t map(int32_t x, int32_t in_min, int32_t in_max, int32_t out_max, int32_t out_min)
{
    int16_t value = ((x - in_min) * (out_min - out_max) / (in_max - in_min) + out_max);
    if(value < out_min) return (int16_t)out_min;
    if(value > out_max) return (int16_t)out_max;
    return value;
}