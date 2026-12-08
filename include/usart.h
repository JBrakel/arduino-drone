#ifndef USART_H
#define USART_H

#include <stdio.h>
#include <avr/io.h>
#include "config.h"

// =========================
// USART Function Prototypes
// =========================
/**
 * @brief Initialize USART0 with baudrate and 8N1 frame format
 */
void usart_init(void);

/**
 * @brief Transmit a null-terminated string via USART0
 * @param data Pointer to null-terminated string
 */
void usart_tx(char *data);

/**
 * @brief Receive one character via USART0 (non-blocking)
 * @param c Pointer where the received character is stored
 * @return 1 if a character was received, 0 if nothing arrived
 */
uint8_t usart_rx(char *c);

#endif // USART_H