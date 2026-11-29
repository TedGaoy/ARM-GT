#ifndef DR_MOTOR_H
#define DR_MOTOR_H

#include "bsp_can.h"
#include "dr_protocol.h"

#include <stdint.h>

typedef struct
{
    uint8_t node_id;
    uint8_t initialized;
    uint8_t read_pending;
    uint8_t response_pending;
    uint8_t feedback_valid;
    uint8_t periodic_valid;
    uint16_t read_key, read_type;
    uint8_t parameter_only; /* Startup service has paused and drained periodic feedback. */
    uint32_t no_echo_replies;
    float angle_deg;
    float speed_rpm;
    float torque_nm;
    uint32_t last_feedback_ms;
    uint32_t feedback_count;
    uint32_t decode_errors;
    uint32_t unrelated_frames;
    dr_parameter_response_t response;
} dr_motor_t;

void DrMotor_Init(dr_motor_t *motor, uint8_t node_id);
uint8_t DrMotor_SendSetFeedbackInterval(dr_motor_t *motor, uint32_t interval_ms);
uint8_t DrMotor_SendEnableFeedback(dr_motor_t *motor);
bsp_can_result_t DrMotor_SetFeedbackEnabled(dr_motor_t *motor, uint8_t enabled);
uint8_t DrMotor_SendReadFeedbackEnable(dr_motor_t *motor);
bsp_can_result_t DrMotor_ReadProperty(dr_motor_t *motor, uint16_t key, dr_param_type_t type);
bsp_can_result_t DrMotor_WriteAngleRangeProperty(dr_motor_t *motor, uint16_t key, float value);
bsp_can_result_t DrMotor_SendStandbyPosition(dr_motor_t *motor, float angle_deg, float speed_rpm, float accel_rpm_s);
bsp_can_result_t DrMotor_SendEStop(dr_motor_t *motor);
bsp_can_result_t DrMotor_SendPositionPoint(dr_motor_t *motor, float angle_deg, float speed_rpm);
bsp_can_result_t DrMotor_SendPositionPointPair(dr_motor_t *first, dr_motor_t *second,
                                              const float angle_deg[2], const float speed_rpm[2]);
bsp_can_result_t DrMotor_SendGravityPair(dr_motor_t *first, dr_motor_t *second,
    uint8_t position_mode, const float angle_deg[2], const float torque_nm[2]);
bsp_can_result_t DrMotor_SendTorque(dr_motor_t *motor, float native_nm);
void DrMotor_HandleFrame(dr_motor_t *motor, const bsp_can_frame_t *frame, uint32_t now_ms);
uint8_t DrMotor_TakeResponse(dr_motor_t *motor, dr_parameter_response_t *response);
uint32_t DrMotor_FeedbackAge(const dr_motor_t *motor, uint32_t now_ms);
uint8_t DrMotor_IsOnline(const dr_motor_t *motor, uint32_t now_ms, uint32_t timeout_ms);

#endif
