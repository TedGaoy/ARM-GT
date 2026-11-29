#ifndef DR_ARM_DIAGNOSTICS_SNAPSHOT_H
#define DR_ARM_DIAGNOSTICS_SNAPSHOT_H

#include "dr_arm_common.h"
#include "dr_motor_service.h"
#include "dr_standby_return.h"
#include "self_ctrl_app_config.h"
#if SELF_CTRL_STATIC_CALIBRATION != 0
#include "dr_static_calibration.h"
#endif
#if SELF_CTRL_MODEL_OBSERVER != 0
#include "dr_model_observer.h"
#endif
#if SELF_CTRL_GRAVITY_OUTPUT != 0
#include "dr_gravity_runtime.h"
#include "dr_teach_stream.h"
#endif

#include <stdint.h>

typedef enum
{
    DR_STANDBY_STOP_NONE = 0,
    DR_STANDBY_STOP_BUSY,
    DR_STANDBY_STOP_FAILED,
    DR_STANDBY_STOP_QUEUED,
    DR_STANDBY_STOP_TRANSMITTED,
    DR_STANDBY_STOP_UNCONFIRMED
} dr_standby_stop_state_t;

typedef struct
{
    dr_standby_reason_t reason;
    uint32_t timestamp_ms;
    uint32_t feedback_age_ms;
    float angle_deg;
    float speed_rpm;
    float target_deg;
    uint8_t can_id;
    uint8_t active_can_id;
    uint8_t online_mask, valid_mask, setup_mask;
    uint8_t send_result;
} dr_standby_abort_snapshot_t;

typedef struct dr_arm_diagnostics_snapshot
{
    uint32_t seq;
    uint32_t timestamp_ms;
    uint32_t cycle_count;
    uint32_t missed_deadlines;
    uint8_t control_mode;
    uint8_t online_mask;
    uint8_t valid_mask;
    uint8_t setup_done_mask;
    uint8_t setup_unverified_mask;
    uint8_t mechanical_ready_mask;
    uint8_t model_ready;
    uint8_t torque_ready;
    dr_motor_native_state_t joint[DR_ARM_JOINT_COUNT];
    bsp_can_stats_t can;
    float command_target_deg;
    uint8_t command_can_id;
    uint8_t position_hold_mask;
    uint8_t stop_attempts;
    uint8_t stop_state;
    uint8_t active_axis_mask;
    uint8_t stop_axis_mask;
    uint8_t stop_can_ok_mask;
    uint8_t direction_probe_stage; /* 0 home, 1..8 out/back for J1/4/5/6, 9 done. */
    float pair_target_deg[2];
    dr_motor_angle_range_t j6_range;
    dr_motor_angle_range_t j12_range[2];
    float j6_target_deg;
    dr_standby_abort_snapshot_t standby_abort;
#if SELF_CTRL_STATIC_CALIBRATION != 0
    dr_static_cal_status_t static_cal;
    dr_motor_info_t motor_info[3];
#endif
#if SELF_CTRL_MODEL_OBSERVER != 0
    /* Filled in the telemetry task's local copy, never consumed by control. */
    dr_model_observer_output_t model_observer;
    uint32_t model_compute_us, model_compute_max_us;
    uint32_t telemetry_stack_free_bytes;
    uint8_t model_timing_valid;
#endif
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    dr_gravity_runtime_diagnostics_t gravity;
    dr_teach_status_t teach;
#endif
#if SELF_CTRL_GRAVITY_OUTPUT != 0 || SELF_CTRL_STATIC_CALIBRATION != 0
    uint32_t control_stack_free_bytes;
#endif
} dr_arm_diagnostics_snapshot_t;

void DrArmDiagnosticsSnapshot_Init(void);
void DrArmDiagnosticsSnapshot_Publish(const dr_arm_diagnostics_snapshot_t *snapshot);
uint8_t DrArmDiagnosticsSnapshot_Read(dr_arm_diagnostics_snapshot_t *snapshot);

#endif
