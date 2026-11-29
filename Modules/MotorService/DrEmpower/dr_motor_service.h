#ifndef DR_MOTOR_SERVICE_H
#define DR_MOTOR_SERVICE_H

#include "bsp_can.h"

#include <stdint.h>

typedef enum
{
    DR_MOTOR_SLOT_J1 = 0,
    DR_MOTOR_SLOT_J2,
    DR_MOTOR_SLOT_J3,
    DR_MOTOR_SLOT_J4,
    DR_MOTOR_SLOT_J5,
    DR_MOTOR_SLOT_J6,
    DR_MOTOR_SLOT_COUNT
} dr_motor_service_slot_t;

typedef enum
{
    DR_SETUP_IDLE = 0,
    DR_SETUP_SET_INTERVAL,
    DR_SETUP_ENABLE_FEEDBACK,
    DR_SETUP_VERIFY_WAIT,
    DR_SETUP_DONE,
    DR_SETUP_UNVERIFIED
} dr_setup_state_t;

typedef enum
{
    DR_MOTOR_SERVICE_OK = 0,
    DR_MOTOR_SERVICE_INVALID_ARGUMENT,
    DR_MOTOR_SERVICE_NOT_INITIALIZED,
    DR_MOTOR_SERVICE_OUTPUT_DISABLED,
    DR_MOTOR_SERVICE_TX_FAILED,
    DR_MOTOR_SERVICE_TX_BUSY,
    DR_MOTOR_SERVICE_WRONG_OWNER
} dr_motor_service_result_t;

typedef struct
{
    uint8_t can_id;
    uint8_t valid;
    uint8_t online;
    float angle_deg;
    float speed_rpm;
    float torque_nm;
    uint32_t feedback_age_ms;
    uint32_t feedback_count;
} dr_motor_native_state_t;

typedef struct
{
    uint8_t initialized;
    uint8_t online_mask;
    uint8_t valid_mask;
    uint8_t setup_done_mask;
    uint8_t setup_unverified_mask;
    uint8_t setup_resend_used;
    uint32_t update_count;
    uint32_t rx_processed;
    uint32_t rx_unmapped;
    uint32_t setup_tx_failed;
    bsp_can_stats_t can;
} dr_motor_service_status_t;

typedef struct
{
    uint8_t state; /* 0 pending, 1 verified, 2 read/invalid-value failure. */
    uint8_t limited, attempts, error; /* 1 timeout, 2 invalid, 3 send, 4 not quiet, 5 restore, 6 outside new range, 7 readback mismatch. */
    uint8_t config_enabled, runtime_enabled;
    uint8_t phase; /* 0 init, 1 quiet, 2 read, 3 restore, 4 drain, 5 stream verify, 6 done, 7 write, 8 wait CAN, 9 drain writes. */
    uint8_t write_mask; /* Completed writes, key order: cfg flag/min/max, runtime flag/min/max. */
    uint32_t no_echo_replies;
    uint16_t key;
    float min_deg, max_deg;
    float config_min_deg, config_max_deg, runtime_min_deg, runtime_max_deg;
} dr_motor_angle_range_t;

void DrMotorService_GetJ6Range(dr_motor_angle_range_t *range);
void DrMotorService_GetJ12Range(uint8_t slot, dr_motor_angle_range_t *range);
typedef struct {
    uint8_t can_id,state,error,valid_mask;
    float values[4]; /* Raw gear ratio, motor torque constant, current limit, torque limit. */
} dr_motor_info_t;
void DrMotorService_GetMotorInfo(dr_motor_info_t info[3]);
uint8_t DrMotorService_StartupQueriesFinished(void);
void DrMotorService_CancelPending(void);

typedef enum
{
    DR_MOTION_OWNER_NONE = 0,
    DR_MOTION_OWNER_POSITION,
    DR_MOTION_OWNER_GRAVITY
} dr_motion_owner_t;

/* Owned and called only by the control task. Does not send a mode command. */
void DrMotorService_SetMotionOwner(dr_motion_owner_t owner);
dr_motor_service_result_t DrMotorService_Init(void);
void DrMotorService_Update(uint32_t now_ms);
dr_motor_service_result_t DrMotorService_GetNativeState(dr_motor_service_slot_t slot,
                                                        uint32_t now_ms,
                                                        dr_motor_native_state_t *state);
void DrMotorService_GetStatus(uint32_t now_ms, dr_motor_service_status_t *status);
uint8_t DrMotorService_GetExpectedCanId(dr_motor_service_slot_t slot);

dr_motor_service_result_t DrMotorService_SendStandbySegment(dr_motor_service_slot_t slot, uint32_t now_ms,
                                                            float angle_deg, float speed_rpm, float accel_rpm_s);
dr_motor_service_result_t DrMotorService_StopStandbyAxis(dr_motor_service_slot_t slot);
/* Native streamed position + signed velocity feedforward, torque is always 0.
 * Allows one axis or any two axes, after full-batch prevalidation.
 * Four-axis samples are split by the executor, sharing one trajectory time. */
dr_motor_service_result_t DrMotorService_SendStandbyPoints(uint8_t mask, uint32_t now_ms,
                                                         const float angle_deg[6], const float speed_rpm[6]);

/* Legacy position/speed and raw axis-state entry points remain disabled.
 * Native SendTorque is allowed only for the gravity owner in its active profile;
 * the integrated runtime uses whole-vector validation and paired submission. */
dr_motor_service_result_t DrMotorService_SendPosition(uint8_t slot, float position_deg);
dr_motor_service_result_t DrMotorService_SendSpeed(uint8_t slot, float speed_rpm);
dr_motor_service_result_t DrMotorService_SendTorque(uint8_t slot, float torque_nm);
/* Gravity runtime only. Native output-axis Nm; validate all six before any
 * pair is sent. No online gate here: normal exit must be able to reduce the
 * last torque even when feedback is temporarily unavailable. */
dr_motor_service_result_t DrMotorService_SendGravityPoints(uint8_t mask, uint8_t position_mode,
    const float angle_deg[6], const float native_nm[6]);
dr_motor_service_result_t DrMotorService_SetRunMode(uint8_t slot, uint8_t mode);

#endif
