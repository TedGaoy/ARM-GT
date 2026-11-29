#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "bsp_can_ring.h"

#include <stdint.h>

typedef enum
{
    BSP_CAN_OK = 0,
    BSP_CAN_BUSY,
    BSP_CAN_ERROR,
    BSP_CAN_INVALID_ARGUMENT
} bsp_can_result_t;

typedef struct
{
    uint32_t rx_frames;
    uint32_t rx_rejected;
    uint32_t rx_overflow;
    uint32_t tx_requests;
    uint32_t tx_enqueued;
    uint32_t tx_busy;
    uint32_t tx_error;
    uint32_t tx_completed;
    uint32_t tx_failed;
    uint32_t tx_arbitration_lost, tx_bus_error, tx_cancelled;
    uint32_t first_fail_id, first_fail_tsr, first_fail_esr;
    uint8_t tx_in_flight;
    uint32_t hal_error;
    uint32_t bus_off_count;
    uint8_t bus_off;
    uint8_t rx_depth;
} bsp_can_stats_t;

bsp_can_result_t BspCan_Init(void);
bsp_can_result_t BspCan_Send(const bsp_can_frame_t *frame);
bsp_can_result_t BspCan_SendPair(const bsp_can_frame_t *first, const bsp_can_frame_t *second);
uint8_t BspCan_Pop(bsp_can_frame_t *frame);
void BspCan_PollErrors(void);
void BspCan_GetStats(bsp_can_stats_t *stats);
/* Nonblocking abort; collect completion before permitting another command. */
void BspCan_CancelPending(void);

#endif
