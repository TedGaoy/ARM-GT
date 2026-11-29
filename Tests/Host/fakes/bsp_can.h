#ifndef TEST_FAKE_BSP_CAN_H
#define TEST_FAKE_BSP_CAN_H
#include "../../../UserDrivers/BSP/bsp_can.h"
void FakeCan_Reset(void);
uint8_t FakeCan_Inject(const bsp_can_frame_t *frame);
uint32_t FakeCan_TxCount(void);

#endif
