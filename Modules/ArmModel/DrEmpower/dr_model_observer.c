#include "dr_model_observer.h"

#include "dr_arm_model.h"
#include "dr_mechanical_user_config.h"

#include <stddef.h>
#include <string.h>

void DrModelObserver_Compute(const dr_native_feedback_t native[DR_ARM_JOINT_COUNT],
                              uint8_t fresh_mask, dr_model_observer_output_t *out)
{
    uint8_t i;
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    out->result = DR_MODEL_OBSERVE_INVALID;
    if (native == NULL) return;
    if (fresh_mask != 0x3fu) { out->result = DR_MODEL_OBSERVE_STALE; return; }
    for (i = 0u; i < DR_ARM_JOINT_COUNT; ++i)
    {
        dr_joint_feedback_t joint;
        const dr_joint_adapter_result_t result =
            DrJointAdapter_FeedbackToSi(DrMechanicalUserConfig_Get(i), &native[i], &joint);
        if (result != DR_ADAPTER_OK)
        {
            out->result = result == DR_ADAPTER_NOT_CONFIGURED ?
                DR_MODEL_OBSERVE_MAPPING : DR_MODEL_OBSERVE_INVALID;
            return;
        }
        out->position_rad[i] = joint.position_rad;
        out->position_mask |= (uint8_t)(1u << i);
    }
    out->result = DrArmModel_ComputeGravityTorque(out->position_rad, out->model_compensation_nm) ==
                  DR_ARM_MODEL_OK ? DR_MODEL_OBSERVE_OK : DR_MODEL_OBSERVE_BACKEND;
}
