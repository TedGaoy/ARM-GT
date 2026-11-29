#include "dr_model_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "dr_model_urdf_data.inc"

const dr_arm_model_parameters_t *DrModelConfig_Get(void){return &s_model;}

uint8_t DrModelConfig_BuildForBaseGravity(const arm_vec3_t *gravity_base,
                                         dr_arm_model_parameters_t *out)
{
    uint8_t i;
    float norm = 0.0f;
    if (out == NULL) return 0u;
    memset(out, 0, sizeof(*out));
    if (gravity_base == NULL) return 0u;
    for (i = 0u; i < 3u; ++i)
    {
        if (!isfinite(gravity_base->v[i])) return 0u;
        norm += gravity_base->v[i] * gravity_base->v[i];
    }
    if (!isfinite(norm) || norm <= 0.0f) return 0u;
    *out = s_model;
    out->gravity_world_m_s2 = *gravity_base;
    out->configured = 1u;
    return 1u;
}
