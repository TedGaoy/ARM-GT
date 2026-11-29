#ifndef BSP_CAN_RING_H
#define BSP_CAN_RING_H

#include <stdint.h>

#define BSP_CAN_RX_RING_CAPACITY (64u)

typedef struct
{
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
    uint32_t rx_ms; /* ISR timestamp in the HAL millisecond timebase */
} bsp_can_frame_t;

typedef struct
{
    bsp_can_frame_t frames[BSP_CAN_RX_RING_CAPACITY];
    uint8_t head;
    uint8_t tail;
    uint8_t count;
} bsp_can_ring_t;

void BspCanRing_Init(bsp_can_ring_t *ring);
uint8_t BspCanRing_Push(bsp_can_ring_t *ring, const bsp_can_frame_t *frame);
uint8_t BspCanRing_Pop(bsp_can_ring_t *ring, bsp_can_frame_t *frame);
uint8_t BspCanRing_Count(const bsp_can_ring_t *ring);

#endif
