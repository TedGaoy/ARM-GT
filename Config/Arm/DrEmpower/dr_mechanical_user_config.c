#include "dr_mechanical_user_config.h"

#include <stddef.h>
#include "self_ctrl_app_config.h"

#if SELF_CTRL_MODEL_OBSERVER != 0
#include "dr_alignment_generated.h"
/* Recorded position signs; gravity trial derives conjugate native Nm signs.
 * This is a protocol/coordinate transform, not an empirical torque calibration. */
static const dr_joint_adapter_config_t s_config[DR_ARM_JOINT_COUNT] = DR_MODEL_JOINT_CONFIG;
#else
static const dr_joint_adapter_config_t s_config[DR_ARM_JOINT_COUNT] = {
    {.can_id=1u, .model=DR_MOTOR_MODEL_PDA_03},
    {.can_id=2u, .model=DR_MOTOR_MODEL_PDA_03},
    {.can_id=3u, .model=DR_MOTOR_MODEL_PDA_03},
    {.can_id=4u, .model=DR_MOTOR_MODEL_PDA_01},
    {.can_id=5u, .model=DR_MOTOR_MODEL_PDA_01},
    {.can_id=6u, .model=DR_MOTOR_MODEL_PDA_01}
};
#endif

const dr_joint_adapter_config_t *DrMechanicalUserConfig_Get(uint8_t joint)
{
    return (joint < DR_ARM_JOINT_COUNT) ? &s_config[joint] : NULL;
}

uint8_t DrMechanicalUserConfig_TorqueReadyMask(void)
{
    uint8_t i, mask = 0u;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
        if (s_config[i].torque_configured == 1u &&
            (s_config[i].torque_direction == 1.0f || s_config[i].torque_direction == -1.0f))
            mask |= (uint8_t)(1u << i);
    return mask;
}

uint8_t DrMechanicalUserConfig_ReadyMask(void)
{
    uint8_t i, mask = 0u;
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
        if (s_config[i].feedback_configured == 1u && s_config[i].zero_configured == 1u)
            mask |= (uint8_t)(1u << i);
    return mask;
}
