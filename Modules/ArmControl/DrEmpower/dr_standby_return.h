#ifndef DR_STANDBY_RETURN_H
#define DR_STANDBY_RETURN_H

#include "dr_arm_common.h"

typedef enum
{
    DR_STANDBY_WAIT_START = 0,
    DR_STANDBY_APPROACH,
    DR_STANDBY_PAUSE_AFTER_PAIR,
    DR_STANDBY_DONE,
    DR_STANDBY_ABORTED
} dr_standby_state_t;

/* First cause is retained until Init; IDs are 1..6, or 0 for a group fault. */
typedef enum
{
    DR_STANDBY_REASON_NONE = 0,
    DR_STANDBY_REASON_CONFIG,
    DR_STANDBY_REASON_STOP,
    DR_STANDBY_REASON_FEEDBACK,
    DR_STANDBY_REASON_PATH,
    DR_STANDBY_REASON_NONFINITE,
    DR_STANDBY_REASON_SPEED,
    DR_STANDBY_REASON_STEP,
    DR_STANDBY_REASON_DRIFT,
    DR_STANDBY_REASON_AXIS_TIMEOUT,
    DR_STANDBY_REASON_SEGMENT_TIMEOUT,
    DR_STANDBY_REASON_SEGMENT_TRAVEL,
    DR_STANDBY_REASON_SEND,
    DR_STANDBY_REASON_BUS_OFF,
    DR_STANDBY_REASON_ID,
    DR_STANDBY_REASON_ENCODER,
    DR_STANDBY_REASON_RANGE
} dr_standby_reason_t;

typedef struct
{
    float target_deg[DR_ARM_JOINT_COUNT]; /* J1..J5 absolute; J6 equivalent orientation. */
    float speed_limit_deg_s;             /* Joint output speed, not motor rotor speed. */
    uint32_t axis_timeout_ms;            /* Validated externally; no default. */
} dr_standby_config_t;

typedef struct
{
    float angle_deg[DR_ARM_JOINT_COUNT];
    float speed_rpm[DR_ARM_JOINT_COUNT]; /* Native output-end feedback. */
    uint8_t fresh_valid_mask; /* One bit per axis; includes freshness and validity. */
    uint8_t path_ready;       /* External admission for the start and ordered path. */
    uint8_t stop_requested;
    uint8_t segment_in_progress; /* Do not advance while a sent segment is settling. */
    uint8_t j6_limited; /* Verified driver config/runtime range intersection. */
    float j6_min_deg, j6_max_deg;
} dr_standby_feedback_t;

typedef struct
{
    dr_standby_state_t state;
    uint8_t target_mask; /* J2+J3, then J1+J4+J5+J6. */
    float speed_limit_rpm; /* Consumer must enforce; this module only plans. */
} dr_standby_plan_t;

typedef struct
{
    dr_standby_config_t config;
    dr_standby_state_t state;
    uint32_t boot_ms;
    uint32_t phase_ms;
    uint8_t step;
    uint8_t completed_mask;
    uint8_t j6_target_resolved;
    dr_standby_reason_t abort_reason;
    uint8_t abort_can_id;
} dr_standby_return_t;

/* Pure planning: no trajectory, driver access or output ownership. */
void DrStandbyReturn_Init(dr_standby_return_t *ctx, uint32_t boot_ms,
                          const dr_standby_config_t *config);
dr_standby_plan_t DrStandbyReturn_Update(dr_standby_return_t *ctx, uint32_t now_ms,
                                        const dr_standby_feedback_t *feedback);
uint8_t DrStandby_SelectEquivalent(float orientation_deg, float current_deg,
                                   uint8_t limited, float min_deg, float max_deg, float *target_deg);

typedef struct
{
    float start_deg[6], delta_deg[6];
    float distance_deg, accel_deg_s2, cruise_deg_s;
    float ramp_s, total_s;
    uint8_t mask, configured;
} dr_standby_trajectory_t;

uint8_t DrStandbyTrajectory_Init(dr_standby_trajectory_t *trajectory, uint8_t mask,
                                 const float start_deg[6], const float target_deg[6],
                                 float max_speed_deg_s, float acceleration_deg_s2);
/* Returns 1 for a valid sample; finished is set only at the final zero velocity. */
uint8_t DrStandbyTrajectory_Sample(const dr_standby_trajectory_t *trajectory, float elapsed_s,
                                  float angle_deg[6], float velocity_deg_s[6], uint8_t *finished);

#endif
