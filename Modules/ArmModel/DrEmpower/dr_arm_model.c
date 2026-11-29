#include "dr_arm_model.h"

#include "dr_gravity_backend.h"

#include <stddef.h>
#include <string.h>
#include <math.h>

static dr_arm_model_parameters_t s_model;
static uint8_t s_ready;

void DrArmModel_Init(const dr_arm_model_parameters_t *parameters)
{
    const float q[DR_ARM_JOINT_COUNT]={0};
    float load[DR_ARM_JOINT_COUNT],comp[DR_ARM_JOINT_COUNT];
    memset(&s_model,0,sizeof(s_model)); s_ready=0u;
    if((parameters!=NULL)&&(parameters->configured==1u)&&
       (DrGravityBackend_Compute(parameters,q,load,comp)==DR_GRAVITY_BACKEND_OK))
    {s_model=*parameters;s_ready=1u;}
}
uint8_t DrArmModel_IsParametersReady(void){return s_ready;}
void DrArmModel_InitForBaseGravity(const dr_arm_model_parameters_t *parameters,
                                  const arm_vec3_t *gravity_base)
{
    const float q[DR_ARM_JOINT_COUNT] = {0};
    float load[DR_ARM_JOINT_COUNT], comp[DR_ARM_JOINT_COUNT], norm = 0.0f;
    uint8_t i;
    memset(&s_model, 0, sizeof(s_model));
    s_ready = 0u;
    if (parameters == NULL || gravity_base == NULL) return;
    for (i = 0u; i < 3u; ++i)
    {
        if (!isfinite(gravity_base->v[i])) return;
        norm += gravity_base->v[i] * gravity_base->v[i];
    }
    if (!isfinite(norm) || norm <= 0.0f) return;
    s_model = *parameters;
    s_model.gravity_world_m_s2 = *gravity_base;
    s_model.configured = 1u;
    s_ready = DrGravityBackend_Compute(&s_model, q, load, comp) == DR_GRAVITY_BACKEND_OK;
}
uint8_t DrArmModel_IsBackendAvailable(void){return 1u;}
dr_arm_model_result_t DrArmModel_ComputeGravityTorque(const float q[DR_ARM_JOINT_COUNT],float out[DR_ARM_JOINT_COUNT])
{
    float load[DR_ARM_JOINT_COUNT];
    uint8_t i;
    if(out!=NULL)for(i=0u;i<DR_ARM_JOINT_COUNT;++i)out[i]=0.0f;
    if((q==NULL)||(out==NULL))return DR_ARM_MODEL_INVALID_ARGUMENT;
    if(s_ready==0u)return DR_ARM_MODEL_NOT_READY;
    return (DrGravityBackend_Compute(&s_model,q,load,out)==DR_GRAVITY_BACKEND_OK)?DR_ARM_MODEL_OK:DR_ARM_MODEL_INVALID_PARAM;
}
