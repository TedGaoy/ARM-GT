#include "bsp_can_ring.h"

#include <stddef.h>
#include <string.h>

void BspCanRing_Init(bsp_can_ring_t *ring)
{
    if (ring != NULL) memset(ring, 0, sizeof(*ring));
}

uint8_t BspCanRing_Push(bsp_can_ring_t *ring, const bsp_can_frame_t *frame)
{
    if ((ring == NULL) || (frame == NULL) || (ring->count >= BSP_CAN_RX_RING_CAPACITY)) return 0u;
    ring->frames[ring->head] = *frame;
    ring->head = (uint8_t)((ring->head + 1u) & (BSP_CAN_RX_RING_CAPACITY - 1u));
    ++ring->count;
    return 1u;
}

uint8_t BspCanRing_Pop(bsp_can_ring_t *ring, bsp_can_frame_t *frame)
{
    if ((ring == NULL) || (frame == NULL) || (ring->count == 0u)) return 0u;
    *frame = ring->frames[ring->tail];
    ring->tail = (uint8_t)((ring->tail + 1u) & (BSP_CAN_RX_RING_CAPACITY - 1u));
    --ring->count;
    return 1u;
}

uint8_t BspCanRing_Count(const bsp_can_ring_t *ring)
{
    return (ring != NULL) ? ring->count : 0u;
}
