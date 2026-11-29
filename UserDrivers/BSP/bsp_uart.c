#include "bsp_uart.h"

#include "usart.h"

#include <stddef.h>
#include "self_ctrl_app_config.h"
#if SELF_CTRL_GRAVITY_OUTPUT != 0
static uint8_t s_rx[256];
static volatile uint32_t s_rx_wraps;
static uint32_t s_rx_read, s_rx_base, s_rx_bytes, s_rx_overflow, s_rx_produced;
static volatile uint8_t s_rx_restart;
static uint32_t rx_produced(void)
{
    uint32_t primask=__get_PRIMASK(),a=0u,b=0u,n=256u,wraps,result;
    uint8_t attempt;
    __disable_irq();
    wraps=s_rx_wraps;
    /* DMA runs while CPU interrupts are masked. Retry only a crossing of TC. */
    for(attempt=0u;attempt<2u;++attempt) {
        a=DMA1->ISR & DMA_ISR_TCIF6;
        n=__HAL_DMA_GET_COUNTER(huart2.hdmarx);
        b=DMA1->ISR & DMA_ISR_TCIF6;
        if(a==b)break;
    }
    if(b || n==0u)++wraps;
    if(!primask)__enable_irq();
    result=wraps*256u+((256u-n)&255u);
    if(attempt==2u || (int32_t)(result-s_rx_produced)<0)return s_rx_produced;
    s_rx_produced=result;return result;
}
#endif
uint8_t BspUart_ReadByte(uint8_t *byte)
{
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    uint32_t produced,available;
    if(s_rx_restart && huart2.RxState==HAL_UART_STATE_READY) {
        s_rx_base=s_rx_bytes;s_rx_read=s_rx_wraps=s_rx_produced=0u;
        s_rx_restart=0u;
        if(HAL_UART_Receive_DMA(&huart2,s_rx,sizeof(s_rx))!=HAL_OK)s_rx_restart=1u;
    }
    if(s_rx_restart)return 0;
    produced=rx_produced();s_rx_bytes=s_rx_base+produced;
    available=produced-s_rx_read;
    if(available>sizeof(s_rx)) {s_rx_overflow+=available-sizeof(s_rx);s_rx_read=produced-sizeof(s_rx);}
    if(s_rx_read==produced)return 0;
    __DMB();*byte=s_rx[s_rx_read&255u];++s_rx_read;return 1;
#else
    (void)byte;return 0;
#endif
}
#if SELF_CTRL_GRAVITY_OUTPUT != 0
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *handle)
{
    if(handle==&huart2) {
        ++s_rx_wraps; /* HAL circular DMA keeps the receive running. */
    }
}
#endif

typedef enum { UART_IDLE = 0, UART_RESERVED, UART_ACTIVE } uart_state_t;

static uint8_t s_tx_buffer[BSP_UART_TX_CAPACITY];
static volatile uart_state_t s_state;
static volatile uint32_t s_started;
static volatile uint32_t s_completed;
static volatile uint32_t s_busy;
static volatile uint32_t s_errors;
static volatile uint32_t s_oversize;

static uint32_t lock(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void unlock(uint32_t primask)
{
    __DMB();
    if (primask == 0u) __enable_irq();
}

void BspUart_Init(void)
{
    s_state = UART_IDLE;
    s_started = s_completed = s_busy = s_errors = s_oversize = 0u;
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    s_rx_wraps=s_rx_read=s_rx_base=s_rx_bytes=s_rx_overflow=s_rx_produced=0u;
    s_rx_restart=0u;
    if(HAL_UART_Receive_DMA(&huart2,s_rx,sizeof(s_rx))!=HAL_OK)s_rx_restart=1u;
#endif
}

uint8_t *BspUart_Acquire(uint16_t *capacity)
{
    uint32_t primask;
    if (capacity == NULL) return NULL;
    primask = lock();
    if (s_state != UART_IDLE)
    {
        ++s_busy;
        unlock(primask);
        return NULL;
    }
    s_state = UART_RESERVED;
    *capacity = BSP_UART_TX_CAPACITY;
    unlock(primask);
    return s_tx_buffer;
}

uint8_t BspUart_Commit(uint16_t length)
{
    uint32_t primask = lock();
    if ((s_state != UART_RESERVED) || (length == 0u) || (length > BSP_UART_TX_CAPACITY))
    {
        if (length > BSP_UART_TX_CAPACITY) ++s_oversize;
        if (s_state == UART_RESERVED) s_state = UART_IDLE;
        unlock(primask);
        return 0u;
    }
    s_state = UART_ACTIVE;
    unlock(primask);
    {
        /* USART2 is the dedicated debug port; USART1 is reserved for external communication. */
        const HAL_StatusTypeDef result = HAL_UART_Transmit_IT(&huart2, s_tx_buffer, length);
        if (result != HAL_OK)
        {
            primask = lock();
            if (result == HAL_BUSY) ++s_busy;
            else ++s_errors;
            s_state = UART_IDLE;
            unlock(primask);
            return 0u;
        }
    }
    ++s_started;
    return 1u;
}

void BspUart_Release(void)
{
    uint32_t primask = lock();
    if (s_state == UART_RESERVED) s_state = UART_IDLE;
    unlock(primask);
}

void BspUart_GetStats(bsp_uart_stats_t *stats)
{
    uint32_t primask;
    if (stats == NULL) return;
    primask = lock();
    stats->started = s_started;
    stats->completed = s_completed;
    stats->busy = s_busy;
    stats->errors = s_errors;
    stats->oversize = s_oversize;
    stats->active = (s_state != UART_IDLE) ? 1u : 0u;
    stats->rx_bytes=stats->rx_overflow=0u;
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    stats->rx_bytes=s_rx_bytes;stats->rx_overflow=s_rx_overflow;
#endif
    unlock(primask);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *handle)
{
    if (handle == &huart2)
    {
        ++s_completed;
        s_state = UART_IDLE;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle)
{
    if (handle == &huart2)
    {
        ++s_errors;
        if(handle->gState==HAL_UART_STATE_READY)s_state = UART_IDLE;
#if SELF_CTRL_GRAVITY_OUTPUT != 0
        /* DMA abort/error completion owns RxState. Rearm later in DrArmTask,
         * never recursively from the UART error interrupt. TX remains owned
         * by its completion callback and is not restarted here. */
        s_rx_restart=1u;
#endif
    }
}
