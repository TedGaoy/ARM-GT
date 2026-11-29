#ifndef DR_JOINT_ADAPTER_H
#define DR_JOINT_ADAPTER_H

#include <stdint.h>

typedef enum
{
    DR_ADAPTER_OK = 0,
    DR_ADAPTER_INVALID_ARGUMENT,
    DR_ADAPTER_NOT_CONFIGURED,
    DR_ADAPTER_INVALID_CONFIG,
    DR_ADAPTER_NON_FINITE
} dr_joint_adapter_result_t;

typedef enum { DR_MOTOR_MODEL_PDA_03 = 3, DR_MOTOR_MODEL_PDA_01 = 1 } dr_motor_model_t;

typedef struct
{
    uint8_t can_id;
    dr_motor_model_t model;
    uint8_t feedback_configured;
    uint8_t zero_configured;
    uint8_t limits_configured;
    uint8_t torque_configured;
    float zero_deg;
    float position_direction;
    float velocity_direction;
    float torque_direction;
    float position_min_rad;
    float position_max_rad;
} dr_joint_adapter_config_t;

typedef struct { float angle_deg; float speed_rpm; float torque_nm; } dr_native_feedback_t;
typedef struct { float position_rad; float velocity_rad_s; float torque_nm; } dr_joint_feedback_t;

dr_joint_adapter_result_t DrJointAdapter_FeedbackToSi(
    const dr_joint_adapter_config_t *config,
    const dr_native_feedback_t *native,
    dr_joint_feedback_t *joint);
/* Model Nm -> native output-axis Nm. No extra transmission conversion. */
dr_joint_adapter_result_t DrJointAdapter_TorqueToNative(
    const dr_joint_adapter_config_t *config, float torque_nm, float *native_nm);

#endif
