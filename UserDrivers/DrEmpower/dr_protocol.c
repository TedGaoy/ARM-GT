#include "dr_protocol.h"

#include <math.h>
#include <string.h>

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int16_t get_i16(const uint8_t *p)
{
    const uint16_t raw = get_u16(p);
    int16_t v;
    memcpy(&v, &raw, sizeof(v));
    return v;
}

static float get_f32(const uint8_t *p)
{
    const uint32_t raw = get_u32(p);
    float v;
    memcpy(&v, &raw, sizeof(v));
    return v;
}

static dr_proto_result_t begin(uint8_t node, uint8_t cmd, dr_can_frame_t *out)
{
    uint16_t id;
    dr_proto_result_t result;
    if (out == NULL) return DR_PROTO_ERR_NULL;
    result = DrProtocol_ComposeStandardId(node, cmd, &id);
    if (result != DR_PROTO_OK) return result;
    memset(out, 0, sizeof(*out));
    out->standard_id = id;
    out->dlc = DR_CAN_DLC;
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_ComposeStandardId(uint8_t node, uint8_t cmd, uint16_t *out_id)
{
    if (out_id == NULL) return DR_PROTO_ERR_NULL;
    if (node > DR_CAN_NODE_ID_MASK) return DR_PROTO_ERR_NODE_ID;
    if (cmd > DR_CAN_CMD_MASK) return DR_PROTO_ERR_CMD;
    *out_id = (uint16_t)(((uint16_t)node << DR_CAN_NODE_ID_SHIFT) | cmd);
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_ParseStandardId(uint16_t id, uint8_t *node, uint8_t *cmd)
{
    if ((node == NULL) || (cmd == NULL)) return DR_PROTO_ERR_NULL;
    if (id > DR_CAN_STANDARD_ID_MAX) return DR_PROTO_ERR_STANDARD_ID;
    *node = (uint8_t)((id >> DR_CAN_NODE_ID_SHIFT) & DR_CAN_NODE_ID_MASK);
    *cmd = (uint8_t)(id & DR_CAN_CMD_MASK);
    return DR_PROTO_OK;
}

static bool valid_type(dr_param_type_t type)
{
    return type <= DR_PARAM_TYPE_INT32;
}

dr_proto_result_t DrProtocol_EncodeAngleTrapezoid(uint8_t node, float angle_deg, float speed_rpm,
                                                float accel_rpm_s, dr_can_frame_t *out)
{
    uint32_t angle_bits;
    dr_proto_result_t result;
    if (node == 0u) return DR_PROTO_ERR_NODE_ID;
    if (!isfinite(angle_deg) || !isfinite(speed_rpm) || !isfinite(accel_rpm_s))
        return DR_PROTO_ERR_NOT_FINITE;
    if (speed_rpm < 0.01f || speed_rpm > 327.67f || accel_rpm_s < 0.01f || accel_rpm_s > 327.67f)
        return DR_PROTO_ERR_VALUE_RANGE;
    result = begin(node, DR_CMD_SET_ANGLE_TRAPEZOID, out);
    if (result != DR_PROTO_OK) return result;
    memcpy(&angle_bits, &angle_deg, sizeof(angle_bits));
    put_u32(&out->data[0], angle_bits);
    put_u16(&out->data[4], (uint16_t)floorf(speed_rpm * 100.0f));
    put_u16(&out->data[6], (uint16_t)floorf(accel_rpm_s * 100.0f));
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_EncodeEStop(uint8_t node, dr_can_frame_t *out)
{
    dr_proto_result_t result;
    if (node == 0u) return DR_PROTO_ERR_NODE_ID;
    result = begin(node, DR_CMD_SYSTEM, out);
    if (result == DR_PROTO_OK) put_u32(&out->data[0], 0x06u);
    return result;
}

dr_proto_result_t DrProtocol_EncodePositionPoint(uint8_t node, float angle_deg, float speed_ff_rpm,
                                                dr_can_frame_t *out)
{
    uint32_t bits;
    int16_t velocity;
    dr_proto_result_t result;
    if (node == 0u) return DR_PROTO_ERR_NODE_ID;
    if (!isfinite(angle_deg) || !isfinite(speed_ff_rpm)) return DR_PROTO_ERR_NOT_FINITE;
    if (speed_ff_rpm < -327.68f || speed_ff_rpm > 327.67f) return DR_PROTO_ERR_VALUE_RANGE;
    result = begin(node, DR_CMD_SET_ANGLE_FEEDFORWARD, out);
    if (result != DR_PROTO_OK) return result;
    memcpy(&bits, &angle_deg, sizeof(bits));
    velocity = (int16_t)(speed_ff_rpm * 100.0f); /* native 0.01 rpm, toward zero */
    put_u32(out->data, bits);
    put_u16(&out->data[4], (uint16_t)velocity);
    /* Bytes 6..7 remain zero: no gravity or torque feedforward. */
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_EncodeReadProperty(uint8_t node, uint16_t key,
                                                dr_param_type_t type, dr_can_frame_t *out)
{
    dr_proto_result_t result;
    if (!valid_type(type)) return DR_PROTO_ERR_PARAM_TYPE;
    result = begin(node, DR_CMD_READ_PROPERTY, out);
    if (result != DR_PROTO_OK) return result;
    put_u16(&out->data[0], key);
    put_u16(&out->data[2], (uint16_t)type);
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_EncodePositionTorque(uint8_t node, float angle_deg,
                                                 float torque_ff_nm, dr_can_frame_t *out)
{
    dr_proto_result_t result;
    if (!isfinite(torque_ff_nm)) return DR_PROTO_ERR_NOT_FINITE;
    if (torque_ff_nm < -327.68f || torque_ff_nm > 327.67f) return DR_PROTO_ERR_VALUE_RANGE;
    result = DrProtocol_EncodePositionPoint(node, angle_deg, 0.0f, out);
    if (result == DR_PROTO_OK)
        put_u16(&out->data[6], (uint16_t)(int16_t)(torque_ff_nm * 100.0f));
    return result;
}

dr_proto_result_t DrProtocol_EncodeTorqueDirect(uint8_t node, float torque_nm, dr_can_frame_t *out)
{
    uint32_t bits;
    dr_proto_result_t result;
    if (node == 0u) return DR_PROTO_ERR_NODE_ID;
    if (!isfinite(torque_nm)) return DR_PROTO_ERR_NOT_FINITE;
    result = begin(node, DR_CMD_SET_TORQUE, out);
    if (result != DR_PROTO_OK) return result;
    memcpy(&bits, &torque_nm, sizeof(bits));
    put_u32(out->data, bits);
    /* Manufacturer set_torque: direct input mode 1; ramp field unused = 0. */
    put_u16(&out->data[6], 1u);
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_EncodeWritePropertyU32(uint8_t node, uint16_t key,
                                                    uint32_t value, dr_can_frame_t *out)
{
    dr_proto_result_t result = begin(node, DR_CMD_WRITE_PROPERTY, out);
    if (result != DR_PROTO_OK) return result;
    put_u16(&out->data[0], key);
    put_u16(&out->data[2], (uint16_t)DR_PARAM_TYPE_UINT32);
    put_u32(&out->data[4], value);
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_EncodeEnableStateFeedback(uint8_t node, bool enable,
                                                       dr_can_frame_t *out)
{
    return DrProtocol_EncodeWritePropertyU32(node, DR_PARAM_KEY_STATE_FEEDBACK_ENABLE,
                                             enable ? 1u : 0u, out);
}

dr_proto_result_t DrProtocol_EncodeWritePropertyF32(uint8_t node, uint16_t key,
                                                    float value, dr_can_frame_t *out)
{
    uint32_t bits;
    dr_proto_result_t result;
    if (node == 0u) return DR_PROTO_ERR_NODE_ID;
    if (!isfinite(value)) return DR_PROTO_ERR_NOT_FINITE;
    result = begin(node, DR_CMD_WRITE_PROPERTY, out);
    if (result != DR_PROTO_OK) return result;
    memcpy(&bits, &value, sizeof(bits));
    put_u16(&out->data[0], key);
    put_u16(&out->data[2], (uint16_t)DR_PARAM_TYPE_FLOAT32);
    put_u32(&out->data[4], bits);
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_EncodeSetStateFeedbackIntervalMs(uint8_t node,
                                                              uint32_t interval_ms,
                                                              dr_can_frame_t *out)
{
    if (interval_ms == 0u) return DR_PROTO_ERR_VALUE_RANGE;
    return DrProtocol_EncodeWritePropertyU32(node,
                                             DR_PARAM_KEY_STATE_FEEDBACK_INTERVAL_MS,
                                             interval_ms, out);
}

static dr_proto_result_t validate_rx(const dr_can_frame_t *frame)
{
    if (frame == NULL) return DR_PROTO_ERR_NULL;
    if (frame->dlc != DR_CAN_DLC) return DR_PROTO_ERR_DLC;
    if (frame->standard_id > DR_CAN_STANDARD_ID_MAX) return DR_PROTO_ERR_STANDARD_ID;
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_DecodeParameterResponse(const dr_can_frame_t *frame,
                                                      dr_parameter_response_t *out)
{
    uint32_t raw;
    if (out == NULL) return DR_PROTO_ERR_NULL;
    if (validate_rx(frame) != DR_PROTO_OK) return validate_rx(frame);
    out->key_echo = get_u16(&frame->data[0]);
    out->type_echo = get_u16(&frame->data[2]);
    raw = get_u32(&frame->data[4]);
    memcpy(&out->value_f32, &raw, sizeof(raw));
    out->value_u32 = raw;
    memcpy(&out->value_i32, &raw, sizeof(raw));
    out->value_u16 = get_u16(&frame->data[4]);
    out->value_i16 = get_i16(&frame->data[4]);
    return DR_PROTO_OK;
}

dr_proto_result_t DrProtocol_DecodeStateFeedbackPayload(const dr_can_frame_t *frame,
                                                         dr_state_feedback_t *out)
{
    dr_proto_result_t result;
    if (out == NULL) return DR_PROTO_ERR_NULL;
    result = validate_rx(frame);
    if (result != DR_PROTO_OK) return result;
    out->angle_deg = get_f32(&frame->data[0]);
    out->speed_rpm = (float)get_i16(&frame->data[4]) * 0.01f;
    out->torque_nm = (float)get_i16(&frame->data[6]) * 0.01f;
    if ((!isfinite(out->angle_deg)) || (!isfinite(out->speed_rpm)) ||
        (!isfinite(out->torque_nm))) return DR_PROTO_ERR_NOT_FINITE;
    return DR_PROTO_OK;
}
