#ifndef DR_MODEL_OBSERVER_H
#define DR_MODEL_OBSERVER_H

#include "dr_arm_common.h"
#include "dr_joint_adapter.h"

typedef enum
{
    DR_MODEL_OBSERVE_WAIT = 0,
    DR_MODEL_OBSERVE_OK,
    DR_MODEL_OBSERVE_STALE,
    DR_MODEL_OBSERVE_MAPPING,
    DR_MODEL_OBSERVE_INVALID,
    DR_MODEL_OBSERVE_BACKEND
} dr_model_observer_result_t;

typedef struct
{
    dr_model_observer_result_t result;
    uint8_t position_mask;
    float position_rad[DR_ARM_JOINT_COUNT];
    float model_compensation_nm[DR_ARM_JOINT_COUNT];
} dr_model_observer_output_t;

/* Pure observation: reads recorded mapping and immutable model only.
 * No motor/service/BSP calls, ownership changes or inferred torque mapping. */
void DrModelObserver_Compute(const dr_native_feedback_t native[DR_ARM_JOINT_COUNT],
                              uint8_t fresh_mask, dr_model_observer_output_t *out);
#endif
