#ifndef DR_GRAVITY_BACKEND_H
#define DR_GRAVITY_BACKEND_H

#include "dr_arm_model.h"

typedef enum
{
    DR_GRAVITY_BACKEND_OK = 0,
    DR_GRAVITY_BACKEND_INVALID_ARGUMENT,
    DR_GRAVITY_BACKEND_INVALID_PARAM
} dr_gravity_backend_result_t;

dr_gravity_backend_result_t DrGravityBackend_Compute(
    const dr_arm_model_parameters_t *model,
    const float position_rad[DR_ARM_JOINT_COUNT],
    float load_nm[DR_ARM_JOINT_COUNT],
    float compensation_nm[DR_ARM_JOINT_COUNT]);

#endif
