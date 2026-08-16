#ifndef USART1_H_
#define USART1_H_

#include "stdbool.h"
#include "stdlib.h"
#include "string.h"
#include "stm32g0xx_hal.h"


typedef struct {
  uint32_t raw_data;
  uint8_t bit_len;
  uint8_t msg_type; // 0: Send, 1: Query
  uint8_t channel;
  uint8_t is_double;
  uint8_t par[10]; // usart1.c ile uyumlu olması için 10'a çekildi veya orayı 12 yapın
} uart_command_t;


uint8_t parse_uart_buffer(uint8_t *buffer, uart_command_t *cmd);
void clone_command(uart_command_t original, uart_command_t *copy);

#endif