#ifndef DR_ARM_TASK_H
#define DR_ARM_TASK_H

#include <stdint.h>

uint8_t DrArmTask_Init(void);
void DrArmTask_Run(void *argument);

#endif
