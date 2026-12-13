#ifndef TIMER_H
#define TIMER_H

#include <stdint.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include "config.h"

void timer_init(void);
uint32_t micros(void);

#endif // TIMER_H
