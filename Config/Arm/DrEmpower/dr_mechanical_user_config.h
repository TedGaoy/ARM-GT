#ifndef DR_MECHANICAL_USER_CONFIG_H
#define DR_MECHANICAL_USER_CONFIG_H

#include "dr_arm_common.h"
#include "dr_joint_adapter.h"

const dr_joint_adapter_config_t *DrMechanicalUserConfig_Get(uint8_t joint);
uint8_t DrMechanicalUserConfig_ReadyMask(void);
uint8_t DrMechanicalUserConfig_TorqueReadyMask(void);

#endif
