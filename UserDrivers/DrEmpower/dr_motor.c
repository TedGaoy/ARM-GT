#include "dr_motor.h"
#include "self_ctrl_app_config.h"

#include <stddef.h>
#include <string.h>

static bsp_can_result_t send_protocol_frame(dr_motor_t *motor, const dr_can_frame_t *source)
{
    bsp_can_frame_t frame;
    uint8_t i;
    if ((motor == NULL) || (source == NULL)) return BSP_CAN_INVALID_ARGUMENT;
    frame.rx_ms = 0u;
    frame.id = source->standard_id;
    frame.dlc = source->dlc;
    for (i = 0u; i < DR_CAN_DLC; ++i) frame.data[i] = source->data[i];
    return BspCan_Send(&frame);
}

void DrMotor_Init(dr_motor_t *motor, uint8_t node_id)
{
    if (motor == NULL) return;
    memset(motor, 0, sizeof(*motor));
    if ((node_id >= 1u) && (node_id <= 63u))
    {
        motor->node_id = node_id;
        motor->initialized = 1u;
    }
}

#if SELF_CTRL_STANDBY_RETURN != 0
bsp_can_result_t DrMotor_SendStandbyPosition(dr_motor_t *motor, float angle_deg, float speed_rpm, float accel_rpm_s)
{
    dr_can_frame_t frame;
    if (motor == NULL || motor->initialized == 0u ||
        DrProtocol_EncodeAngleTrapezoid(motor->node_id, angle_deg, speed_rpm, accel_rpm_s, &frame) != DR_PROTO_OK)
        return BSP_CAN_INVALID_ARGUMENT;
    return send_protocol_frame(motor, &frame);
}

bsp_can_result_t DrMotor_SendEStop(dr_motor_t *motor)
{
    dr_can_frame_t frame;
    if (motor == NULL || motor->initialized == 0u ||
        DrProtocol_EncodeEStop(motor->node_id, &frame) != DR_PROTO_OK) return BSP_CAN_INVALID_ARGUMENT;
    return send_protocol_frame(motor, &frame);
}

bsp_can_result_t DrMotor_SendPositionPoint(dr_motor_t *motor, float angle_deg, float speed_rpm)
{
    dr_can_frame_t frame;
    if (motor == NULL || motor->initialized == 0u ||
        DrProtocol_EncodePositionPoint(motor->node_id, angle_deg, speed_rpm, &frame) != DR_PROTO_OK)
        return BSP_CAN_INVALID_ARGUMENT;
    return send_protocol_frame(motor, &frame);
}

bsp_can_result_t DrMotor_SendPositionPointPair(dr_motor_t *first, dr_motor_t *second,
                                              const float angle_deg[2], const float speed_rpm[2])
{
    dr_motor_t *motors[2] = {first, second};
    bsp_can_frame_t frames[2] = {{0}};
    dr_can_frame_t encoded;
    uint8_t i;
    if (angle_deg == NULL || speed_rpm == NULL) return BSP_CAN_INVALID_ARGUMENT;
    for (i = 0u; i < 2u; ++i)
    {
        if (motors[i] == NULL || motors[i]->initialized == 0u ||
            DrProtocol_EncodePositionPoint(motors[i]->node_id, angle_deg[i], speed_rpm[i], &encoded) != DR_PROTO_OK)
            return BSP_CAN_INVALID_ARGUMENT;
        frames[i].id = encoded.standard_id;
        frames[i].dlc = encoded.dlc;
        memcpy(frames[i].data, encoded.data, 8u);
    }
    return BspCan_SendPair(&frames[0], &frames[1]);
}
#endif

uint8_t DrMotor_SendSetFeedbackInterval(dr_motor_t *motor, uint32_t interval_ms)
{
    dr_can_frame_t frame;
    if ((motor == NULL) || (motor->initialized == 0u)) return 0u;
    if (DrProtocol_EncodeSetStateFeedbackIntervalMs(motor->node_id, interval_ms, &frame) != DR_PROTO_OK) return 0u;
    return send_protocol_frame(motor, &frame) == BSP_CAN_OK;
}

#if SELF_CTRL_GRAVITY_OUTPUT != 0
bsp_can_result_t DrMotor_SendTorque(dr_motor_t *motor, float native_nm)
{
    dr_can_frame_t encoded;
    if (motor == NULL || motor->initialized == 0u ||
        DrProtocol_EncodeTorqueDirect(motor->node_id, native_nm, &encoded) != DR_PROTO_OK)
        return BSP_CAN_INVALID_ARGUMENT;
    return send_protocol_frame(motor, &encoded);
}

bsp_can_result_t DrMotor_SendGravityPair(dr_motor_t *first, dr_motor_t *second,
    uint8_t position_mode, const float angle_deg[2], const float torque_nm[2])
{
    dr_motor_t *motors[2] = {first, second};
    bsp_can_frame_t frames[2] = {{0}};
    uint8_t i;
    if (angle_deg == NULL || torque_nm == NULL || position_mode > 1u ||
        first == NULL || second == NULL || first->node_id == second->node_id)
        return BSP_CAN_INVALID_ARGUMENT;
    for (i = 0u; i < 2u; ++i)
    {
        dr_can_frame_t encoded;
        dr_proto_result_t result;
        if (motors[i]->initialized == 0u) return BSP_CAN_INVALID_ARGUMENT;
        result = position_mode != 0u ?
            DrProtocol_EncodePositionTorque(motors[i]->node_id, angle_deg[i], torque_nm[i], &encoded) :
            DrProtocol_EncodeTorqueDirect(motors[i]->node_id, torque_nm[i], &encoded);
        if (result != DR_PROTO_OK) return BSP_CAN_INVALID_ARGUMENT;
        frames[i].id = encoded.standard_id;
        frames[i].dlc = encoded.dlc;
        memcpy(frames[i].data, encoded.data, 8u);
    }
    return BspCan_SendPair(&frames[0], &frames[1]);
}
#endif

bsp_can_result_t DrMotor_SetFeedbackEnabled(dr_motor_t *motor, uint8_t enabled)
{
    dr_can_frame_t frame;
    if (motor == NULL || motor->initialized == 0u || enabled > 1u ||
        DrProtocol_EncodeEnableStateFeedback(motor->node_id, enabled != 0u, &frame) != DR_PROTO_OK)
        return BSP_CAN_INVALID_ARGUMENT;
    return send_protocol_frame(motor, &frame);
}

uint8_t DrMotor_SendEnableFeedback(dr_motor_t *motor)
{ return DrMotor_SetFeedbackEnabled(motor, 1u) == BSP_CAN_OK; }

uint8_t DrMotor_SendReadFeedbackEnable(dr_motor_t *motor)
{
    return DrMotor_ReadProperty(motor, DR_PARAM_KEY_STATE_FEEDBACK_ENABLE, DR_PARAM_TYPE_UINT32) == BSP_CAN_OK;
}

bsp_can_result_t DrMotor_ReadProperty(dr_motor_t *motor, uint16_t key, dr_param_type_t type)
{
    dr_can_frame_t frame;
    bsp_can_result_t result;
    if ((motor == NULL) || (motor->initialized == 0u) ||
        DrProtocol_EncodeReadProperty(motor->node_id, key, type, &frame) != DR_PROTO_OK)
        return BSP_CAN_INVALID_ARGUMENT;
    result = send_protocol_frame(motor, &frame);
    if (result != BSP_CAN_OK) return result;
    motor->read_key = key;
    motor->read_type = (uint16_t)type;
    motor->read_pending = 1u;
    motor->response_pending = 0u;
    return BSP_CAN_OK;
}

static uint8_t known_property_reply(const dr_parameter_response_t *r)
{
    if (r->type_echo == DR_PARAM_TYPE_UINT32)
        return r->key_echo == DR_PARAM_KEY_STATE_FEEDBACK_ENABLE ||
            r->key_echo == DR_PARAM_KEY_ANGLE_LIMIT_ENABLE ||
            r->key_echo == DR_PARAM_KEY_RUNTIME_ANGLE_LIMIT_ENABLE;
    if (r->type_echo == DR_PARAM_TYPE_FLOAT32)
        return r->key_echo == DR_PARAM_KEY_GEAR_RATIO || r->key_echo == DR_PARAM_KEY_TORQUE_CONSTANT ||
            r->key_echo == DR_PARAM_KEY_CURRENT_LIMIT || r->key_echo == DR_PARAM_KEY_TORQUE_LIMIT ||
            r->key_echo == DR_PARAM_KEY_ANGLE_MIN || r->key_echo == DR_PARAM_KEY_ANGLE_MAX ||
            r->key_echo == DR_PARAM_KEY_RUNTIME_ANGLE_MIN || r->key_echo == DR_PARAM_KEY_RUNTIME_ANGLE_MAX;
    return 0u;
}

#if SELF_CTRL_STANDBY_RETURN != 0
/* Startup service only: explicit node, range keys, no zero/save/reset command. */
bsp_can_result_t DrMotor_WriteAngleRangeProperty(dr_motor_t *motor, uint16_t key, float value)
{
    dr_can_frame_t frame;
    dr_proto_result_t result;
    if (motor == NULL || motor->initialized == 0u) return BSP_CAN_INVALID_ARGUMENT;
    if (key == DR_PARAM_KEY_ANGLE_LIMIT_ENABLE || key == DR_PARAM_KEY_RUNTIME_ANGLE_LIMIT_ENABLE)
    {
        if (value != 0.0f && value != 1.0f) return BSP_CAN_INVALID_ARGUMENT;
        result = DrProtocol_EncodeWritePropertyU32(motor->node_id, key, (uint32_t)value, &frame);
    }
    else if (key == DR_PARAM_KEY_ANGLE_MIN || key == DR_PARAM_KEY_ANGLE_MAX ||
             key == DR_PARAM_KEY_RUNTIME_ANGLE_MIN || key == DR_PARAM_KEY_RUNTIME_ANGLE_MAX)
        result = DrProtocol_EncodeWritePropertyF32(motor->node_id, key, value, &frame);
    else return BSP_CAN_INVALID_ARGUMENT;
    return result == DR_PROTO_OK ? send_protocol_frame(motor, &frame) : BSP_CAN_INVALID_ARGUMENT;
}
#endif

void DrMotor_HandleFrame(dr_motor_t *motor, const bsp_can_frame_t *frame, uint32_t now_ms)
{
    dr_can_frame_t protocol_frame;
    uint8_t node;
    uint8_t cmd;
    uint8_t i;
    if ((motor == NULL) || (frame == NULL) || (motor->initialized == 0u)) return;
    if ((frame->dlc != DR_CAN_DLC) || (frame->id > DR_CAN_STANDARD_ID_MAX))
    {
        ++motor->decode_errors;
        return;
    }
    if (DrProtocol_ParseStandardId((uint16_t)frame->id, &node, &cmd) != DR_PROTO_OK)
    {
        ++motor->decode_errors;
        return;
    }
    if (node != motor->node_id)
    {
        ++motor->unrelated_frames;
        return;
    }
    protocol_frame.standard_id = (uint16_t)frame->id;
    protocol_frame.dlc = frame->dlc;
    for (i = 0u; i < DR_CAN_DLC; ++i) protocol_frame.data[i] = frame->data[i];

    if (cmd == DR_CMD_READ_PROPERTY)
    {
        dr_parameter_response_t response;
        if (motor->parameter_only != 0u)
        {
            const uint8_t no_echo = protocol_frame.data[0] == 0u && protocol_frame.data[1] == 0u &&
                protocol_frame.data[2] == 0u && protocol_frame.data[3] == 0u;
            if (motor->read_pending != 0u && motor->response_pending == 0u &&
                DrProtocol_DecodeParameterResponse(&protocol_frame, &response) == DR_PROTO_OK &&
                (no_echo != 0u || (response.key_echo == motor->read_key && response.type_echo == motor->read_type)))
            {
                /* Manual PDF p.5 example has zero prefix. Preserve that raw
                 * prefix; the request determines value type, never feedback. */
                motor->response = response;
                motor->response_pending = 1u;
                if (no_echo != 0u) ++motor->no_echo_replies;
            }
            return; /* Entire isolated interval is excluded from feedback. */
        }
        /* Exact whitelisted key/type echoes, including late replies, are
         * properties. read_pending alone must never divert periodic feedback.
         * These echo prefixes encode subnormal angles, outside the motor's
         * angle resolution; no broad payload heuristic is used. */
        if (DrProtocol_DecodeParameterResponse(&protocol_frame, &response) == DR_PROTO_OK &&
            known_property_reply(&response) != 0u)
        {
            if (motor->read_pending != 0u && response.key_echo == motor->read_key &&
                response.type_echo == motor->read_type)
            {
                motor->response = response;
                motor->response_pending = 1u;
            }
            return;
        }
    }
    if (cmd == DR_CMD_STATE_FEEDBACK)
    {
        dr_state_feedback_t state;
        if (DrProtocol_DecodeStateFeedbackPayload(&protocol_frame, &state) != DR_PROTO_OK)
        {
            ++motor->decode_errors;
            return;
        }
        motor->angle_deg = state.angle_deg;
        motor->speed_rpm = state.speed_rpm;
        motor->torque_nm = state.torque_nm;
        motor->feedback_valid = 1u;
        motor->periodic_valid = 1u;
        motor->last_feedback_ms = now_ms;
        ++motor->feedback_count;
        return;
    }
    ++motor->unrelated_frames;
}

uint8_t DrMotor_TakeResponse(dr_motor_t *motor, dr_parameter_response_t *response)
{
    if ((motor == NULL) || (response == NULL) || (motor->response_pending == 0u)) return 0u;
    *response = motor->response;
    motor->response_pending = 0u;
    motor->read_pending = 0u;
    return 1u;
}

uint32_t DrMotor_FeedbackAge(const dr_motor_t *motor, uint32_t now_ms)
{
    uint32_t elapsed;
    if (motor == NULL || motor->feedback_valid == 0u) return UINT32_MAX;
    elapsed = now_ms - motor->last_feedback_ms;
    /* An interrupt during this task cycle can timestamp a frame just after
     * the cycle's clock sample. Only that small negative age is clamped. */
    return elapsed >= UINT32_MAX - 1u ? 0u : elapsed;
}

uint8_t DrMotor_IsOnline(const dr_motor_t *motor, uint32_t now_ms, uint32_t timeout_ms)
{
    return DrMotor_FeedbackAge(motor, now_ms) <= timeout_ms ? 1u : 0u;
}
