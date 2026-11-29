#ifndef DR_GRAVITY_CONTROLLER_H
#define DR_GRAVITY_CONTROLLER_H

#include "dr_arm_common.h"

#include <stdint.h>

typedef enum
{
    DR_GRAVITY_DISABLED=0,
    DR_GRAVITY_RAMP_IN,
    DR_GRAVITY_ACTIVE,
    DR_GRAVITY_RAMP_OUT,
    DR_GRAVITY_ZERO_CONFIRM,
    DR_GRAVITY_FAULTED
} dr_gravity_state_t;

typedef struct
{
    uint8_t configured;
    float scale;
    float active_limit_nm[DR_ARM_JOINT_COUNT];
    float continuous_limit_nm[DR_ARM_JOINT_COUNT];
    float slew_nm_s[DR_ARM_JOINT_COUNT];
    float filter_hz;
    uint32_t ramp_in_ms;
    uint32_t ramp_out_ms;
} dr_gravity_controller_config_t;

typedef struct
{
    uint8_t enable;
    uint8_t ready;
    uint8_t estop;
    float dt_s;
    float compensation_nm[DR_ARM_JOINT_COUNT];
} dr_gravity_controller_input_t;

typedef struct
{
    dr_gravity_state_t state;
    uint8_t ownership_active;
    uint8_t zero_reached;
    uint8_t clamp_mask;
    uint8_t rate_mask;
    float torque_nm[DR_ARM_JOINT_COUNT];
} dr_gravity_controller_output_t;

typedef struct
{
    dr_gravity_state_t state;
    uint8_t last_enable;
    float ramp_ms;
    float ramp_out_start[DR_ARM_JOINT_COUNT];
    float filter[DR_ARM_JOINT_COUNT];
    float previous[DR_ARM_JOINT_COUNT];
} dr_gravity_controller_t;

void DrGravityController_Init(dr_gravity_controller_t *controller);
/* enable is a level: waiting for ready never consumes an enable edge.
 * Loss of ready finishes a bounded exit from the last produced output without
 * reading an unavailable model target. Re-entry waits for ConfirmZeroSent.
 * Invalid input/configuration and estop latch FAULTED; owner must stop/reset.
 * zero_reached describes the requested output, not measured motor torque. */
uint8_t DrGravityController_Update(dr_gravity_controller_t *controller,
                                   const dr_gravity_controller_config_t *config,
                                   const dr_gravity_controller_input_t *input,
                                   dr_gravity_controller_output_t *output);
void DrGravityController_ConfirmZeroSent(dr_gravity_controller_t *controller);

#endif
