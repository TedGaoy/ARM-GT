#include "dr_arm_model.h"
#include "dr_gravity_backend.h"
#include "dr_model_config.h"
#include <math.h>
#include <stdio.h>
#include <stddef.h>

#include "dr_urdf_gravity_cases.inc"

int DrUrdfGravityTest(void)
{
    dr_arm_model_parameters_t model;
    arm_vec3_t gravity={{0.0f,0.0f,-9.80665f}};
    float q[6]={0},load[6],comp[6],wrapped[6];
    float max_error=0.0f;
    size_t n;
    unsigned j;
    int failures=0;
#define VERIFY(x) do { if(!(x)) { printf("URDF FAIL line %d: %s\n",__LINE__,#x); ++failures; } } while(0)
    DrArmModel_Init(DrModelConfig_Get());
    VERIFY(DrArmModel_IsParametersReady()==0u);
    VERIFY(DrArmModel_ComputeGravityTorque(q,comp)==DR_ARM_MODEL_NOT_READY);
    VERIFY(DrModelConfig_BuildForBaseGravity(NULL,&model)==0u);
    gravity.v[2]=NAN;
    VERIFY(DrModelConfig_BuildForBaseGravity(&gravity,&model)==0u);
    for(n=0;n<sizeof(urdf_cases)/sizeof(urdf_cases[0]);++n)
    {
        for(j=0;j<3;++j) gravity.v[j]=urdf_cases[n].g[j];
        VERIFY(DrModelConfig_BuildForBaseGravity(&gravity,&model)==1u);
        VERIFY(DrGravityBackend_Compute(&model,urdf_cases[n].q,load,comp)==DR_GRAVITY_BACKEND_OK);
        for(j=0;j<6;++j)
        {
            const float error=fabsf(comp[j]-urdf_cases[n].expected[j]);
            if(error>max_error) max_error=error;
            VERIFY(error<0.00002f);
            VERIFY(fabsf(comp[j]+load[j])<0.000001f);
            q[j]=urdf_cases[n].q[j]+6.283185307179586f;
        }
        VERIFY(DrGravityBackend_Compute(&model,q,load,wrapped)==DR_GRAVITY_BACKEND_OK);
        for(j=0;j<6;++j) VERIFY(fabsf(wrapped[j]-comp[j])<0.00002f);
        DrArmModel_Init(&model);
        VERIFY(DrArmModel_IsParametersReady()==1u);
        VERIFY(DrArmModel_ComputeGravityTorque(urdf_cases[n].q,wrapped)==DR_ARM_MODEL_OK);
        for(j=0;j<6;++j) VERIFY(fabsf(wrapped[j]-comp[j])<0.000001f);
    }
    model.link[0].parent_rotation.m[0][0]=0.0f;
    DrArmModel_Init(&model);
    VERIFY(DrArmModel_IsParametersReady()==0u);
    model=*DrModelConfig_Get();model.base_rotation.m[0][0]=-1.0f;
    VERIFY(DrGravityBackend_Compute(&model,q,load,comp)==DR_GRAVITY_BACKEND_INVALID_PARAM);
    model=*DrModelConfig_Get();model.link[0].angle_offset_rad=NAN;
    VERIFY(DrGravityBackend_Compute(&model,q,load,comp)==DR_GRAVITY_BACKEND_INVALID_PARAM);
    DrArmModel_Init(DrModelConfig_Get());
    VERIFY(DrArmModel_IsParametersReady()==0u);
    printf("URDF gravity: 97 poses x 6 axes, max potential-gradient error %.9g Nm\n",(double)max_error);
    return failures;
}
