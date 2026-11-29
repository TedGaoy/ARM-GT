#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

#define BSP_UART_TX_CAPACITY (768u)

typedef struct
{
    uint32_t started;
    uint32_t completed;
    uint32_t busy;
    uint32_t errors;
    uint32_t oversize;
    uint8_t active;
    uint32_t rx_bytes, rx_overflow;
} bsp_uart_stats_t;

void BspUart_Init(void);
uint8_t *BspUart_Acquire(uint16_t *capacity);
uint8_t BspUart_Commit(uint16_t length);
void BspUart_Release(void);
void BspUart_GetStats(bsp_uart_stats_t *stats);
uint8_t BspUart_ReadByte(uint8_t *byte);

#endif
