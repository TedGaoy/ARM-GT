#ifndef FAKE_UART_H
#define FAKE_UART_H
#include <stdint.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY} HAL_StatusTypeDef;
typedef struct {uint32_t remaining;} DMA_HandleTypeDef;
typedef struct {DMA_HandleTypeDef *hdmarx;uint32_t RxState,gState;} UART_HandleTypeDef;
typedef struct {uint32_t ISR;} dma_regs_t;
extern dma_regs_t fake_dma;
extern UART_HandleTypeDef huart2;
extern uint32_t fake_primask;
#define DMA1 (&fake_dma)
#define DMA_ISR_TCIF6 1u
#define HAL_UART_STATE_READY 0u
#define HAL_UART_STATE_BUSY_RX 1u
#define HAL_UART_STATE_BUSY_TX 2u
#define __HAL_DMA_GET_COUNTER(p) ((p)->remaining)
static inline uint32_t __get_PRIMASK(void) {return fake_primask;}
static inline void __disable_irq(void) {fake_primask=1;}
static inline void __enable_irq(void) {fake_primask=0;}
static inline void __DMB(void) {}
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h);
#endif
