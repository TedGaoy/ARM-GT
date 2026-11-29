#include "can.h"
#include "../../UserDrivers/BSP/bsp_can.h"
#include <stdio.h>
#include <string.h>

CAN_TypeDef test_can_device;
CAN_HandleTypeDef hcan={&test_can_device,0u};
static unsigned failures,rx_pending;
static uint32_t tick_ms=1234u;
#define CHECK(x) do {if(!(x)){fprintf(stderr,"%d: %s\n",__LINE__,#x);++failures;}}while(0)
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,CAN_FilterTypeDef *f){(void)h;(void)f;return HAL_OK;}
int HAL_CAN_Start(CAN_HandleTypeDef *h){h->State=HAL_CAN_STATE_LISTENING;return HAL_OK;}
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h,uint32_t n){(void)h;(void)n;return HAL_OK;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h)
{
    uint32_t i,n=0;
    for(i=0;i<3;++i)if((h->Instance->TSR&(CAN_TSR_TME0<<i))!=0)++n;
    return n;
}
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *header,uint8_t *data,uint32_t *mailbox)
{(void)h;(void)header;(void)data;(void)mailbox;return HAL_ERROR;}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h,uint32_t fifo){(void)h;(void)fifo;return rx_pending;}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t fifo,CAN_RxHeaderTypeDef *header,uint8_t *data)
{
    (void)h;(void)fifo;
    *header=(CAN_RxHeaderTypeDef){.StdId=0x3eu,.DLC=8u};
    memset(data,0,8);rx_pending=0u;return HAL_OK;
}
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h){(void)h;return 0u;}
uint32_t HAL_GetTick(void){return tick_ms;}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h);

int main(void)
{
    bsp_can_frame_t a={.id=0x5bu,.dlc=8u,.data={1,2,3,4,5,6,7,8}};
    bsp_can_frame_t b={.id=0x7bu,.dlc=8u,.data={8,7,6,5,4,3,2,1}};
    bsp_can_frame_t received;
    bsp_can_stats_t stats,before;
    uint32_t all_free=CAN_TSR_TME0|(CAN_TSR_TME0<<1)|(CAN_TSR_TME0<<2);
    CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_ERROR);
    CHECK(BspCan_Init()==BSP_CAN_OK);
    test_can_device.TSR=CAN_TSR_TME0;
    CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_BUSY);
    CHECK(test_can_device.sTxMailBox[0].TIR==0u && test_can_device.sTxMailBox[1].TIR==0u);
    test_can_device.TSR=all_free;
    b.dlc=7u;CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_INVALID_ARGUMENT);
    CHECK(test_can_device.sTxMailBox[0].TIR==0u);b.dlc=8u;
    b.id=0x800u;CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_INVALID_ARGUMENT);b.id=0x7bu;
    CHECK(BspCan_SendPair(&a,NULL)==BSP_CAN_INVALID_ARGUMENT);
    test_can_device.ESR=CAN_ESR_BOFF;
    CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_ERROR);
    test_can_device.ESR=0u;
    BspCan_GetStats(&before);
    test_can_device.TSR=(CAN_TSR_TME0<<1)|(CAN_TSR_TME0<<2);
    CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_OK);
    CHECK(test_can_device.sTxMailBox[0].TIR==0u);
    CHECK(test_can_device.sTxMailBox[1].TIR==(a.id<<21|1u));
    CHECK(test_can_device.sTxMailBox[2].TIR==(b.id<<21|1u));
    CHECK(test_can_device.sTxMailBox[1].TDLR==0x04030201u && test_can_device.sTxMailBox[1].TDHR==0x08070605u);
    CHECK(test_can_device.sTxMailBox[2].TDLR==0x05060708u && test_can_device.sTxMailBox[2].TDHR==0x01020304u);
    /* Plain host memory does not implement the hardware W1C writes made
     * above. Model their effect: mailboxes 1/2 pending, no completion yet. */
    test_can_device.TSR=CAN_TSR_TME0;
    BspCan_GetStats(&stats);
    CHECK(stats.tx_enqueued==before.tx_enqueued+2u && stats.tx_in_flight==0x06u);
    CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_BUSY);
    /* Model W1C completion flags explicitly for the next hardware snapshot. */
    test_can_device.TSR=all_free|(3u<<8)|(3u<<16);
    BspCan_GetStats(&stats);
    CHECK(stats.tx_in_flight==0u && stats.tx_completed==before.tx_completed+2u);
    test_can_device.TSR=all_free;
    CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_OK);
    test_can_device.TSR=all_free|3u|(1u<<8); /* One acknowledged, one failed. */
    BspCan_GetStats(&stats);
    CHECK(stats.tx_in_flight==0u && stats.tx_failed==before.tx_failed+1u);
    CHECK(stats.tx_completed==before.tx_completed+3u);
    /* Arbitration loss does not complete or fail a submitted transaction. */
    test_can_device.TSR=all_free;
    CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_OK);
    test_can_device.sTxMailBox[0].TIR&=~CAN_TI0R_TXRQ;
    test_can_device.TSR=all_free|CAN_TSR_RQCP0|CAN_TSR_ALST0|(3u<<8);
    BspCan_GetStats(&stats);
    CHECK(stats.tx_arbitration_lost==1u && stats.tx_in_flight==1u);
    CHECK(stats.tx_failed==before.tx_failed+1u && stats.tx_completed==before.tx_completed+4u);
    CHECK((test_can_device.sTxMailBox[0].TIR&CAN_TI0R_TXRQ)!=0u);
    test_can_device.TSR=all_free|3u;
    BspCan_GetStats(&stats);
    CHECK(stats.tx_completed==before.tx_completed+5u && stats.tx_in_flight==0u);
    /* TERR is terminal; never replay a motion point after a bus error. */
    test_can_device.TSR=all_free;CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_OK);
    test_can_device.sTxMailBox[0].TIR&=~CAN_TI0R_TXRQ;
    test_can_device.TSR=all_free|CAN_TSR_RQCP0|CAN_TSR_TERR0|(3u<<8);
    BspCan_GetStats(&stats);
    CHECK(stats.tx_bus_error==1u && stats.tx_in_flight==0u);
    CHECK((test_can_device.sTxMailBox[0].TIR&CAN_TI0R_TXRQ)==0u);
    /* Cancel before collecting ALST: no stale point is resubmitted. */
    test_can_device.TSR=all_free;CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_OK);
    test_can_device.sTxMailBox[0].TIR&=~CAN_TI0R_TXRQ;
    test_can_device.TSR=all_free|5u;
    BspCan_CancelPending();
    CHECK(test_can_device.TSR==(CAN_TSR_ABRQ0<<8) && (test_can_device.sTxMailBox[0].TIR&CAN_TI0R_TXRQ)==0u);
    test_can_device.TSR=all_free|(1u<<8);BspCan_GetStats(&stats);
    CHECK(stats.tx_in_flight==0u && stats.tx_cancelled==2u);
    /* The original six-second wait bounds arbitration and pending mailboxes. */
    test_can_device.TSR=all_free;CHECK(BspCan_SendPair(&a,&b)==BSP_CAN_OK);
    tick_ms+=5999u;test_can_device.TSR=all_free|5u;BspCan_GetStats(&stats);
    CHECK(stats.tx_in_flight==3u);
    tick_ms+=1u;
    test_can_device.sTxMailBox[0].TIR&=~CAN_TI0R_TXRQ;
    test_can_device.TSR=all_free|5u;BspCan_GetStats(&stats);
    CHECK(stats.tx_in_flight==2u && test_can_device.TSR==(CAN_TSR_ABRQ0<<8));
    CHECK((test_can_device.sTxMailBox[0].TIR&CAN_TI0R_TXRQ)==0u);
    test_can_device.TSR=all_free|(1u<<8);BspCan_GetStats(&stats);
    CHECK(stats.tx_in_flight==0u);
    tick_ms=1234u;
    rx_pending=1u;HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
    CHECK(BspCan_Pop(&received)==1u && received.rx_ms==1234u && received.id==0x3eu);
    return failures==0u?0:1;
}
