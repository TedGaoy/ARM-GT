/**
 * @file dr_protocol.h
 * @brief Pure-C subset of the proven DrEmpower protocol used by Self_Ctrl.
 *
 * Units remain native: angle deg, speed rpm, protocol torque N.m.  This layer
 * contains no mechanical direction, ratio, HAL, RTOS, allocation, or logging.
 */
#ifndef DR_PROTOCOL_H
#define DR_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define DR_CAN_DLC (8u)
#define DR_CAN_CMD_MASK (0x1fu)
#define DR_CAN_NODE_ID_SHIFT (5u)
#define DR_CAN_NODE_ID_MASK (0x3fu)
#define DR_CAN_STANDARD_ID_MAX (0x7ffu)
#define DR_CMD_STATE_FEEDBACK (0x1eu)
#define DR_PARAM_KEY_STATE_FEEDBACK_ENABLE (22001u)
#define DR_PARAM_KEY_STATE_FEEDBACK_INTERVAL_MS (31002u)
/* Manufacturer communication protocol 240627: config and runtime angle limits. */
#define DR_PARAM_KEY_ANGLE_LIMIT_ENABLE (31201u)
#define DR_PARAM_KEY_ANGLE_MIN (31202u)
#define DR_PARAM_KEY_ANGLE_MAX (31203u)
#define DR_PARAM_KEY_RUNTIME_ANGLE_MIN (38004u)
#define DR_PARAM_KEY_RUNTIME_ANGLE_MAX (38005u)
#define DR_PARAM_KEY_RUNTIME_ANGLE_LIMIT_ENABLE (38006u)
#define DR_PARAM_KEY_GEAR_RATIO (31204u)
#define DR_PARAM_KEY_TORQUE_CONSTANT (33104u)
#define DR_PARAM_KEY_CURRENT_LIMIT (33105u)
#define DR_PARAM_KEY_TORQUE_LIMIT (33107u)

typedef enum
{
    DR_CMD_SYSTEM = 0x08u,
    DR_CMD_SET_ANGLE_TRAPEZOID = 0x1au,
    DR_CMD_SET_ANGLE_FEEDFORWARD = 0x1bu,
    DR_CMD_SET_SPEED = 0x1cu,
    DR_CMD_SET_TORQUE = 0x1du,
    DR_CMD_READ_PROPERTY = 0x1eu,
    DR_CMD_WRITE_PROPERTY = 0x1fu
} dr_cmd_t;

typedef enum
{
    DR_PARAM_TYPE_FLOAT32 = 0,
    DR_PARAM_TYPE_UINT16 = 1,
    DR_PARAM_TYPE_INT16 = 2,
    DR_PARAM_TYPE_UINT32 = 3,
    DR_PARAM_TYPE_INT32 = 4
} dr_param_type_t;

typedef struct
{
    uint16_t standard_id;
    uint8_t dlc;
    uint8_t data[DR_CAN_DLC];
} dr_can_frame_t;

typedef enum
{
    DR_PROTO_OK = 0,
    DR_PROTO_ERR_NULL,
    DR_PROTO_ERR_NODE_ID,
    DR_PROTO_ERR_CMD,
    DR_PROTO_ERR_DLC,
    DR_PROTO_ERR_STANDARD_ID,
    DR_PROTO_ERR_PARAM_TYPE,
    DR_PROTO_ERR_VALUE_RANGE,
    DR_PROTO_ERR_NOT_FINITE
} dr_proto_result_t;

typedef struct
{
    uint16_t key_echo;
    uint16_t type_echo;
    float value_f32;
    uint32_t value_u32;
    int32_t value_i32;
    uint16_t value_u16;
    int16_t value_i16;
} dr_parameter_response_t;

typedef struct
{
    float angle_deg;
    float speed_rpm;
    float torque_nm;
} dr_state_feedback_t;

dr_proto_result_t DrProtocol_ComposeStandardId(uint8_t node_id, uint8_t cmd, uint16_t *out_id);
dr_proto_result_t DrProtocol_ParseStandardId(uint16_t id, uint8_t *node_id, uint8_t *cmd);
dr_proto_result_t DrProtocol_EncodeAngleTrapezoid(uint8_t node, float angle_deg, float speed_rpm,
                                                float accel_rpm_s, dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodeEStop(uint8_t node, dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodePositionPoint(uint8_t node, float angle_deg, float speed_ff_rpm,
                                                dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodePositionTorque(uint8_t node, float angle_deg,
                                                 float torque_ff_nm, dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodeTorqueDirect(uint8_t node, float torque_nm, dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodeReadProperty(uint8_t node_id, uint16_t key,
                                                dr_param_type_t type, dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodeWritePropertyU32(uint8_t node_id, uint16_t key,
                                                    uint32_t value, dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodeWritePropertyF32(uint8_t node_id, uint16_t key,
                                                    float value, dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodeEnableStateFeedback(uint8_t node_id, bool enable,
                                                       dr_can_frame_t *out);
dr_proto_result_t DrProtocol_EncodeSetStateFeedbackIntervalMs(uint8_t node_id,
                                                              uint32_t interval_ms,
                                                              dr_can_frame_t *out);
dr_proto_result_t DrProtocol_DecodeParameterResponse(const dr_can_frame_t *frame,
                                                      dr_parameter_response_t *out);
dr_proto_result_t DrProtocol_DecodeStateFeedbackPayload(const dr_can_frame_t *frame,
                                                         dr_state_feedback_t *out);

#endif
