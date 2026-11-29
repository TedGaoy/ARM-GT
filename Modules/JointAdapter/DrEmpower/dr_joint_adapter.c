#include "dr_joint_adapter.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define DEG_TO_RAD (0.01745329251994329577f)
#define RPM_TO_RAD_S (0.10471975511965977462f)

dr_joint_adapter_result_t DrJointAdapter_TorqueToNative(
    const dr_joint_adapter_config_t *config, float torque_nm, float *native_nm)
{
    if (config == NULL || native_nm == NULL) return DR_ADAPTER_INVALID_ARGUMENT;
    if (config->torque_configured != 1u) return DR_ADAPTER_NOT_CONFIGURED;
    if (config->torque_direction != 1.0f && config->torque_direction != -1.0f)
        return DR_ADAPTER_INVALID_CONFIG;
    if (!isfinite(torque_nm)) return DR_ADAPTER_NON_FINITE;
    *native_nm = torque_nm * config->torque_direction;
    return DR_ADAPTER_OK;
}

dr_joint_adapter_result_t DrJointAdapter_FeedbackToSi(
    const dr_joint_adapter_config_t *config,
    const dr_native_feedback_t *native,
    dr_joint_feedback_t *joint)
{
    if ((config == NULL) || (native == NULL) || (joint == NULL))
        return DR_ADAPTER_INVALID_ARGUMENT;
    memset(joint, 0, sizeof(*joint));
    if (config->feedback_configured != 1u) return DR_ADAPTER_NOT_CONFIGURED;
    if ((config->zero_configured != 1u) ||
        ((config->position_direction != 1.0f) && (config->position_direction != -1.0f)) ||
        ((config->velocity_direction != 1.0f) && (config->velocity_direction != -1.0f)))
        return DR_ADAPTER_INVALID_CONFIG;
    if ((!isfinite(native->angle_deg)) || (!isfinite(native->speed_rpm)) ||
        (!isfinite(native->torque_nm)) || (!isfinite(config->zero_deg)))
        return DR_ADAPTER_NON_FINITE;
    joint->position_rad = (native->angle_deg - config->zero_deg) *
                          config->position_direction * DEG_TO_RAD;
    joint->velocity_rad_s = native->speed_rpm * config->velocity_direction * RPM_TO_RAD_S;
    if (!isfinite(joint->position_rad) || !isfinite(joint->velocity_rad_s))
    {
        memset(joint, 0, sizeof(*joint));
        return DR_ADAPTER_NON_FINITE;
    }
    joint->torque_nm = native->torque_nm;
    if (config->torque_configured == 1u)
    {
        if ((config->torque_direction != 1.0f) && (config->torque_direction != -1.0f))
            return DR_ADAPTER_INVALID_CONFIG;
        joint->torque_nm *= config->torque_direction;
    }
    return DR_ADAPTER_OK;
}
