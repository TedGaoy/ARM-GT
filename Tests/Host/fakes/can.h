#ifndef TEST_CAN_HAL_H
#define TEST_CAN_HAL_H
#include <stdint.h>
typedef struct { volatile uint32_t TIR,TDTR,TDLR,TDHR; } CAN_TxMailBox_TypeDef;
typedef struct { volatile uint32_t ESR,TSR; CAN_TxMailBox_TypeDef sTxMailBox[3]; } CAN_TypeDef;
typedef struct { CAN_TypeDef *Instance; uint32_t State; } CAN_HandleTypeDef;
typedef struct
{
    uint32_t FilterBank,FilterMode,FilterScale,FilterIdHigh,FilterIdLow;
    uint32_t FilterMaskIdHigh,FilterMaskIdLow,FilterFIFOAssignment,FilterActivation,SlaveStartFilterBank;
} CAN_FilterTypeDef;
typedef struct { uint32_t StdId,IDE,RTR,DLC,TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
extern CAN_HandleTypeDef hcan;
extern CAN_TypeDef test_can_device;
#define CAN1 (&test_can_device)
#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_CAN_STATE_LISTENING 2u
#define CAN_ESR_BOFF (1u<<2)
#define CAN_TSR_RQCP0 1u
#define CAN_TSR_TXOK0 2u
#define CAN_TSR_ALST0 4u
#define CAN_TSR_TERR0 8u
#define CAN_TSR_ABRQ0 128u
#define CAN_TSR_TME0 (1u<<26)
#define CAN_TI0R_STID_Pos 21u
#define CAN_TI0R_TXRQ 1u
#define CAN_FILTERMODE_IDMASK 0u
#define CAN_FILTERSCALE_32BIT 1u
#define CAN_RX_FIFO0 0u
#define ENABLE 1u
#define DISABLE 0u
#define CAN_IT_RX_FIFO0_MSG_PENDING 2u
#define CAN_IT_BUSOFF 4u
#define CAN_IT_ERROR 8u
#define CAN_ID_STD 0u
#define CAN_RTR_DATA 0u
#define HAL_CAN_ERROR_BOF 1u
static inline uint32_t __get_PRIMASK(void){return 0u;}
static inline void __disable_irq(void){}
static inline void __enable_irq(void){}
static inline void __DMB(void){}
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,CAN_FilterTypeDef *f);
int HAL_CAN_Start(CAN_HandleTypeDef *h);
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h,uint32_t n);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h);
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *header,uint8_t *data,uint32_t *mailbox);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h,uint32_t fifo);
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t fifo,CAN_RxHeaderTypeDef *header,uint8_t *data);
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h);
uint32_t HAL_GetTick(void);
#endif
