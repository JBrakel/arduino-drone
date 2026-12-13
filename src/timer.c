#include "timer.h"

// 16 MHz: 255 → 31 µs + 7/8
#define FRACT_PER_US 8UL
#define BASE_FRACT_OVERFLOW (510UL * FRACT_PER_US / (F_CPU / 1000000UL))
#define US_WHOLE_PER_OVERFLOW (BASE_FRACT_OVERFLOW / FRACT_PER_US) 
#define US_FRACT_PER_OVERFLOW (BASE_FRACT_OVERFLOW % FRACT_PER_US)

static volatile uint32_t counter_us;
static uint8_t counter_fract_us;

// 1 tick = 1 / 16 MHz = 0.0625 µs
// 1 period = 255 steps up (0 → 255) plus 255 steps down (255 → 0) = 510 ticks
// 510 × 0.0625 µs = 31.875 µs between two ISR calls
ISR(TIMER0_OVF_vect){
  counter_us += US_WHOLE_PER_OVERFLOW;
  counter_fract_us += US_FRACT_PER_OVERFLOW;
  if(counter_fract_us >= FRACT_PER_US){
    counter_fract_us -= FRACT_PER_US;
    counter_us++;
  }
}


void timer_init(void){
  TIMSK0 = (1 << TOIE0);
}


uint32_t micros(void){
  uint8_t sreg = SREG;
  cli();
  uint32_t counter_us_local = counter_us;
  SREG = sreg;
  return counter_us_local;
}
