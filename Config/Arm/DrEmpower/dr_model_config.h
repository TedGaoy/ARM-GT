#ifndef DR_MODEL_CONFIG_H
#define DR_MODEL_CONFIG_H

#include "dr_arm_model.h"

const dr_arm_model_parameters_t *DrModelConfig_Get(void);

/* Pure computation in the URDF base frame: q[i] is URDF joint_(i+1) radians,
 * compensation is conjugate to that URDF coordinate (NOT native motor torque).
 * Gravity must be supplied in base_link coordinates. Does not configure the
 * runtime, adapter, angle mapping, mechanical limits or output permissions.
 * DrModelConfig_Get() remains unconfigured until installation is commissioned.
 */
uint8_t DrModelConfig_BuildForBaseGravity(const arm_vec3_t *gravity_base,
                                         dr_arm_model_parameters_t *out);

#endif
