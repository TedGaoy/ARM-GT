#ifndef DR_ARM_MODEL_H
#define DR_ARM_MODEL_H

#include "dr_arm_common.h"

#include <stdint.h>

typedef struct
{
    arm_vec3_t parent_translation_m;
    arm_mat3_t parent_rotation;
    arm_vec3_t axis_local;
    float angle_offset_rad;
    float mass_kg;
    arm_vec3_t com_local_m;
} dr_arm_model_link_t;

typedef struct
{
    uint8_t configured;
    arm_vec3_t gravity_world_m_s2;
    arm_vec3_t base_position_m;
    arm_mat3_t base_rotation;
    dr_arm_model_link_t link[DR_ARM_JOINT_COUNT];
} dr_arm_model_parameters_t;

typedef enum
{
    DR_ARM_MODEL_OK = 0,
    DR_ARM_MODEL_NOT_READY,
    DR_ARM_MODEL_INVALID_ARGUMENT,
    DR_ARM_MODEL_INVALID_PARAM
} dr_arm_model_result_t;

void DrArmModel_Init(const dr_arm_model_parameters_t *parameters);
/* Build the installation into the existing static model; no extra model copy
 * on the small MCU stack. Geometry may be unconfigured for installation. */
void DrArmModel_InitForBaseGravity(const dr_arm_model_parameters_t *parameters,
                                  const arm_vec3_t *gravity_base);
uint8_t DrArmModel_IsParametersReady(void);
uint8_t DrArmModel_IsBackendAvailable(void);
dr_arm_model_result_t DrArmModel_ComputeGravityTorque(
    const float position_rad[DR_ARM_JOINT_COUNT],
    float compensation_nm[DR_ARM_JOINT_COUNT]);

#endif
