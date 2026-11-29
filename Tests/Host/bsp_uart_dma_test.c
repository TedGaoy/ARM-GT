#ifdef NDEBUG
#undef NDEBUG
#endif
#include "bsp_uart.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
dma_regs_t fake_dma;
static DMA_HandleTypeDef dma;
UART_HandleTypeDef huart2={&dma,0,0};
uint32_t fake_primask;
static uint8_t *rx;
static unsigned dma_starts,tx_starts;
static HAL_StatusTypeDef rx_result=HAL_OK;
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{
    ++dma_starts;
    if(rx_result!=HAL_OK)return rx_result;
    assert(n==256);rx=p;h->hdmarx->remaining=n;fake_dma.ISR=0;
    h->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *h,uint8_t *p,uint16_t n)
{ assert(p && n);++tx_starts;h->gState=HAL_UART_STATE_BUSY_TX;return HAL_OK; }
static void produce(unsigned start,unsigned count,int dispatch)
{
    unsigned i;
    for(i=0;i<count;++i) {
        unsigned offset=(256-dma.remaining)&255u;rx[offset]=(uint8_t)(start+i);
        if(--dma.remaining==0) {
            dma.remaining=256;fake_dma.ISR|=DMA_ISR_TCIF6;
            if(dispatch) {fake_dma.ISR=0;HAL_UART_RxCpltCallback(&huart2);}
        }
    }
}
static void read_bytes(unsigned start,unsigned n)
{
    unsigned i;uint8_t b=0;
    for(i=0;i<n;++i) {assert(BspUart_ReadByte(&b));assert(b==(uint8_t)(start+i));}
}
int main(void)
{
    unsigned n;uint8_t b=0;uint16_t cap=0;bsp_uart_stats_t stats;
    BspUart_Init();assert(dma_starts==1);
    for(n=0;n<200;++n) {produce(n*38,38,1);read_bytes(n*38,38);assert(!BspUart_ReadByte(&b));}
    BspUart_GetStats(&stats);assert(stats.rx_bytes==7600 && stats.rx_overflow==0);
    assert(dma_starts==1); /* No per-byte rearm. */
    /* One pending TC while CPU IRQs are masked must not lose a complete wrap. */
    BspUart_Init();produce(0,250,1);read_bytes(0,250);
    produce(250,40,0);assert(fake_dma.ISR);read_bytes(250,40);
    fake_dma.ISR=0;HAL_UART_RxCpltCallback(&huart2);assert(!BspUart_ReadByte(&b));
    BspUart_GetStats(&stats);assert(stats.rx_bytes==290);
    /* Exact end-of-buffer observation before reload / TC flag visibility. */
    BspUart_Init();produce(0,255,1);read_bytes(0,255);
    rx[255]=255;dma.remaining=0;assert(BspUart_ReadByte(&b) && b==255);
    dma.remaining=256;assert(!BspUart_ReadByte(&b));
    HAL_UART_RxCpltCallback(&huart2);assert(!BspUart_ReadByte(&b));
    /* Backlog over capacity is counted, not mistaken for an empty buffer. */
    BspUart_Init();produce(0,300,1);read_bytes(44,256);
    BspUart_GetStats(&stats);assert(stats.rx_overflow==44 && stats.rx_bytes==300);
    /* UART RX error cannot release an active TX or recursively start DMA. */
    assert(BspUart_Acquire(&cap) && cap==768);assert(BspUart_Commit(10));n=dma_starts;
    huart2.RxState=HAL_UART_STATE_READY;HAL_UART_ErrorCallback(&huart2);
    assert(dma_starts==n);assert(!BspUart_Acquire(&cap));
    assert(!BspUart_ReadByte(&b));assert(dma_starts==n+1);assert(!BspUart_Acquire(&cap));
    produce(100,38,1);read_bytes(100,38);
    huart2.gState=HAL_UART_STATE_READY;HAL_UART_TxCpltCallback(&huart2);
    assert(BspUart_Acquire(&cap));BspUart_Release();assert(tx_starts==1);
    /* A failed rearm is retried later; no ISR recursion or fake success. */
    huart2.RxState=HAL_UART_STATE_READY;HAL_UART_ErrorCallback(&huart2);rx_result=HAL_BUSY;
    assert(!BspUart_ReadByte(&b));rx_result=HAL_OK;assert(!BspUart_ReadByte(&b));
    produce(200,38,1);read_bytes(200,38);
    puts("UART DMA: bursts, wrap, pending TC, overflow, errors, deferred recovery and TX ownership pass");
    return 0;
}
