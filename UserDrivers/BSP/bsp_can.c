#include "bsp_can.h"

#include "can.h"
#include "dr_runtime_user_config.h"

#include <stddef.h>
#include <string.h>

#define BSP_CAN_ISR_DRAIN_MAX (8u)

static bsp_can_ring_t s_rx_ring;
static volatile uint32_t s_rx_frames;
static volatile uint32_t s_rx_rejected;
static volatile uint32_t s_rx_overflow;
static uint32_t s_tx_requests;
static volatile uint32_t s_tx_enqueued;
static volatile uint32_t s_tx_busy;
static volatile uint32_t s_tx_error;
static uint32_t s_tx_completed;
static uint32_t s_tx_failed;
static uint32_t s_pending_mailboxes;
static uint32_t s_cancel_mailboxes;
static uint32_t s_tx_started_ms[3];
static uint32_t s_tx_arbitration_lost, s_tx_bus_error, s_tx_cancelled;
static uint32_t s_first_fail_id, s_first_fail_tsr, s_first_fail_esr;
static volatile uint32_t s_hal_error;
static volatile uint32_t s_bus_off_count;
static volatile uint8_t s_bus_off;
static uint8_t s_initialized;

static uint32_t enter_critical(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return primask;
}

static void exit_critical(uint32_t primask)
{
    __DMB();
    if (primask == 0u) __enable_irq();
}

bsp_can_result_t BspCan_Init(void)
{
    CAN_FilterTypeDef filter = {0};
    if (s_initialized != 0u) return BSP_CAN_OK;

    BspCanRing_Init(&s_rx_ring);
    filter.FilterBank = 0u;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0u;
    filter.FilterIdLow = 0u;
    filter.FilterMaskIdHigh = 0u;
    filter.FilterMaskIdLow = 0u;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14u;
    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) return BSP_CAN_ERROR;
    if (HAL_CAN_Start(&hcan) != HAL_OK) return BSP_CAN_ERROR;
    if (HAL_CAN_ActivateNotification(&hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_BUSOFF | CAN_IT_ERROR) != HAL_OK)
        return BSP_CAN_ERROR;
    s_initialized = 1u;
    return BSP_CAN_OK;
}

/* Single TX task; TX mailbox interrupts are not enabled. Read completion
 * before a mailbox can be reused. TXOK is a CAN acknowledgement, not motion. */
static void collect_tx(void)
{
    const uint32_t tsr = hcan.Instance->TSR;
    const uint32_t now = HAL_GetTick();
    uint32_t mailbox;
    for (mailbox = 0u; mailbox < 3u; ++mailbox)
    {
        const uint32_t bit = 1u << mailbox;
        const uint32_t done = CAN_TSR_RQCP0 << (8u * mailbox);
        if ((s_pending_mailboxes & bit) == 0u) continue;
        if ((tsr & done) == 0u)
        {
            if ((s_cancel_mailboxes & bit) == 0u &&
                (uint32_t)(now - s_tx_started_ms[mailbox]) >= DR_CAN_TX_WAIT_MS)
            {
                s_cancel_mailboxes |= bit;
                hcan.Instance->TSR = CAN_TSR_ABRQ0 << (8u * mailbox);
            }
            continue;
        }
        if ((tsr & (CAN_TSR_TXOK0 << (8u * mailbox))) != 0u) ++s_tx_completed;
        else
        {
            const uint32_t errors = tsr >> (8u * mailbox);
            if ((errors & CAN_TSR_ALST0) != 0u) ++s_tx_arbitration_lost;
            if ((errors & CAN_TSR_TERR0) != 0u) ++s_tx_bus_error;
            /* NART stays enabled: retry ONLY arbitration loss, which proves
             * this frame did not transmit. One attempt per task collection,
             * bounded by the original transaction deadline, never a loop. */
            if ((errors & (CAN_TSR_ALST0 | CAN_TSR_TERR0)) == CAN_TSR_ALST0 &&
                (s_cancel_mailboxes & bit) == 0u &&
                (uint32_t)(now - s_tx_started_ms[mailbox]) < DR_CAN_TX_WAIT_MS)
            {
                hcan.Instance->TSR = done;
                hcan.Instance->sTxMailBox[mailbox].TIR |= CAN_TI0R_TXRQ;
                continue;
            }
            if (s_tx_failed == 0u)
            {
                s_first_fail_id = hcan.Instance->sTxMailBox[mailbox].TIR >> CAN_TI0R_STID_Pos;
                s_first_fail_tsr = tsr;
                s_first_fail_esr = hcan.Instance->ESR;
            }
            ++s_tx_failed;
            if ((s_cancel_mailboxes & bit) != 0u) ++s_tx_cancelled;
        }
        hcan.Instance->TSR = done;
        s_pending_mailboxes &= ~bit;
        s_cancel_mailboxes &= ~bit;
    }
}

bsp_can_result_t BspCan_Send(const bsp_can_frame_t *frame)
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox;
    ++s_tx_requests;
    if ((frame == NULL) || (frame->id > 0x7ffu) || (frame->dlc > 8u))
        return BSP_CAN_INVALID_ARGUMENT;
    if (s_initialized == 0u || (hcan.Instance->ESR & CAN_ESR_BOFF) != 0u)
    {
        ++s_tx_error;
        return BSP_CAN_ERROR;
    }
    collect_tx();
    /* One in flight is enough for this position-only profile. This also
     * prevents HAL from reusing a mailbox that completed during this call. */
    if (s_pending_mailboxes != 0u || HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0u)
    {
        ++s_tx_busy;
        return BSP_CAN_BUSY;
    }
    header.StdId = frame->id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = frame->dlc;
    header.TransmitGlobalTime = DISABLE;
    if (HAL_CAN_AddTxMessage(&hcan, &header, (uint8_t *)frame->data, &mailbox) != HAL_OK)
    {
        ++s_tx_error;
        return BSP_CAN_ERROR;
    }
    ++s_tx_enqueued;
    s_pending_mailboxes |= mailbox;
    for (uint32_t i = 0u; i < 3u; ++i)
        if ((mailbox & (1u << i)) != 0u) s_tx_started_ms[i] = HAL_GetTick();
    return BSP_CAN_OK;
}

uint8_t BspCan_Pop(bsp_can_frame_t *frame)
{
    uint8_t result;
    const uint32_t primask = enter_critical();
    result = BspCanRing_Pop(&s_rx_ring, frame);
    exit_critical(primask);
    return result;
}

/* Single control-task producer. Load two reserved free mailboxes before
 * either TXRQ is set, so a busy condition never releases only one point.
 * Register packing follows HAL_CAN_AddTxMessage for standard data frames. */
bsp_can_result_t BspCan_SendPair(const bsp_can_frame_t *first, const bsp_can_frame_t *second)
{
    const bsp_can_frame_t *frames[2] = {first, second};
    uint8_t slots[2], count = 0u, i;
    uint32_t tsr, primask;
    s_tx_requests += 2u;
    for (i = 0u; i < 2u; ++i)
        if (frames[i] == NULL || frames[i]->id > 0x7ffu || frames[i]->dlc != 8u)
            return BSP_CAN_INVALID_ARGUMENT;
    if (s_initialized == 0u || hcan.State != HAL_CAN_STATE_LISTENING ||
        (hcan.Instance->ESR & CAN_ESR_BOFF) != 0u)
    { ++s_tx_error; return BSP_CAN_ERROR; }
    collect_tx();
    tsr = hcan.Instance->TSR;
    for (i = 0u; i < 3u && count < 2u; ++i)
        if ((tsr & (CAN_TSR_TME0 << i)) != 0u) slots[count++] = i;
    if (s_pending_mailboxes != 0u || count < 2u)
    { ++s_tx_busy; return BSP_CAN_BUSY; }
    for (i = 0u; i < 2u; ++i)
    {
        const bsp_can_frame_t *f = frames[i];
        CAN_TxMailBox_TypeDef *mailbox = &hcan.Instance->sTxMailBox[slots[i]];
        hcan.Instance->TSR = CAN_TSR_RQCP0 << (8u * slots[i]);
        mailbox->TIR = f->id << CAN_TI0R_STID_Pos;
        mailbox->TDTR = 8u;
        mailbox->TDLR = (uint32_t)f->data[0] | ((uint32_t)f->data[1] << 8) |
            ((uint32_t)f->data[2] << 16) | ((uint32_t)f->data[3] << 24);
        mailbox->TDHR = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) |
            ((uint32_t)f->data[6] << 16) | ((uint32_t)f->data[7] << 24);
    }
    primask = enter_critical();
    s_pending_mailboxes = (1u << slots[0]) | (1u << slots[1]);
    s_tx_started_ms[slots[0]] = s_tx_started_ms[slots[1]] = HAL_GetTick();
    s_tx_enqueued += 2u;
    hcan.Instance->sTxMailBox[slots[0]].TIR |= CAN_TI0R_TXRQ;
    hcan.Instance->sTxMailBox[slots[1]].TIR |= CAN_TI0R_TXRQ;
    exit_critical(primask);
    return BSP_CAN_OK;
}

void BspCan_PollErrors(void)
{
    const uint8_t bus_off_now = ((hcan.Instance->ESR & CAN_ESR_BOFF) != 0u) ? 1u : 0u;
    if ((bus_off_now != 0u) && (s_bus_off == 0u)) ++s_bus_off_count;
    s_bus_off = bus_off_now;
}

void BspCan_CancelPending(void)
{
    s_cancel_mailboxes |= s_pending_mailboxes;
    collect_tx();
    if (s_pending_mailboxes == 0u) return;
    s_cancel_mailboxes |= s_pending_mailboxes;
    /* TSR completion flags are W1C. Write only ABRQ bits: HAL's SET_BIT
     * read/modify/write could erase a peer completion that raced this call. */
    {
        uint32_t requests = 0u;
        for (uint32_t i = 0u; i < 3u; ++i)
            if ((s_pending_mailboxes & (1u << i)) != 0u) requests |= CAN_TSR_ABRQ0 << (8u * i);
        hcan.Instance->TSR = requests;
    }
}

void BspCan_GetStats(bsp_can_stats_t *stats)
{
    uint32_t primask;
    if (stats == NULL) return;
    if (s_initialized != 0u) collect_tx();
    primask = enter_critical();
    stats->rx_frames = s_rx_frames;
    stats->rx_rejected = s_rx_rejected;
    stats->rx_overflow = s_rx_overflow;
    stats->tx_requests = s_tx_requests;
    stats->tx_enqueued = s_tx_enqueued;
    stats->tx_busy = s_tx_busy;
    stats->tx_error = s_tx_error;
    stats->tx_completed = s_tx_completed;
    stats->tx_failed = s_tx_failed;
    stats->tx_arbitration_lost = s_tx_arbitration_lost;
    stats->tx_bus_error = s_tx_bus_error;
    stats->tx_cancelled = s_tx_cancelled;
    stats->first_fail_id = s_first_fail_id;
    stats->first_fail_tsr = s_first_fail_tsr;
    stats->first_fail_esr = s_first_fail_esr;
    stats->tx_in_flight = (uint8_t)s_pending_mailboxes;
    stats->hal_error = s_hal_error;
    stats->bus_off_count = s_bus_off_count;
    stats->bus_off = s_bus_off;
    stats->rx_depth = BspCanRing_Count(&s_rx_ring);
    exit_critical(primask);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *handle)
{
    uint8_t drained = 0u;
    if ((handle == NULL) || (handle->Instance != CAN1)) return;
    while ((HAL_CAN_GetRxFifoFillLevel(handle, CAN_RX_FIFO0) > 0u) &&
           (drained < BSP_CAN_ISR_DRAIN_MAX))
    {
        CAN_RxHeaderTypeDef header;
        bsp_can_frame_t frame;
        if (HAL_CAN_GetRxMessage(handle, CAN_RX_FIFO0, &header, frame.data) != HAL_OK)
        {
            ++s_hal_error;
            break;
        }
        ++drained;
        if ((header.IDE != CAN_ID_STD) || (header.RTR != CAN_RTR_DATA) ||
            (header.DLC > 8u) || (header.StdId > 0x7ffu))
        {
            ++s_rx_rejected;
            continue;
        }
        frame.id = header.StdId;
        frame.dlc = (uint8_t)header.DLC;
        frame.rx_ms = HAL_GetTick();
        if (BspCanRing_Push(&s_rx_ring, &frame) == 0u) ++s_rx_overflow;
        else ++s_rx_frames;
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *handle)
{
    uint32_t error;
    if ((handle == NULL) || (handle->Instance != CAN1)) return;
    error = HAL_CAN_GetError(handle);
    ++s_hal_error;
    if ((error & HAL_CAN_ERROR_BOF) != 0u)
    {
        if (s_bus_off == 0u) ++s_bus_off_count;
        s_bus_off = 1u;
    }
}
