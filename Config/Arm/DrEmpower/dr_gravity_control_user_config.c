#include "dr_gravity_control_user_config.h"
#include "self_ctrl_app_config.h"
#include "dr_gravity_trial_config.h"

#if SELF_CTRL_GRAVITY_OUTPUT != 0
static const dr_gravity_controller_config_t s_config = {
    .configured=1u, .scale=1.0f, .active_limit_nm=DR_GC_LIMITS_NM,
    .continuous_limit_nm=DR_GC_LIMITS_NM, .slew_nm_s=DR_GC_SLEW_NM_S,
    .filter_hz=DR_GC_FILTER_HZ, .ramp_in_ms=DR_GC_RAMP_IN_MS,
    .ramp_out_ms=DR_GC_RAMP_OUT_MS
};
#else
static const dr_gravity_controller_config_t s_config = {0};
#endif
const dr_gravity_controller_config_t *DrGravityControlUserConfig_Get(void){return &s_config;}
