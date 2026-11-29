#include "dr_motor_service.h"

#include "dr_motor.h"
#include "dr_runtime_user_config.h"
#include "dr_standby_limits.h"
#include "dr_setup_policy.h"
#include "self_ctrl_app_config.h"
#include "dr_gravity_control_user_config.h"

#include <stddef.h>
#include <string.h>
#include <math.h>

_Static_assert(DR_MOTOR_SLOT_COUNT == 6, "Self_Ctrl requires six DR joints");
_Static_assert(DR_SETUP_IDLE == DR_SETUP_POLICY_IDLE, "setup enum mismatch");
_Static_assert(DR_SETUP_UNVERIFIED == DR_SETUP_POLICY_UNVERIFIED, "setup enum mismatch");

typedef struct
{
    dr_setup_state_t state;
    uint8_t retries;
    uint32_t state_started_ms;
} setup_slot_t;

static const uint8_t s_can_ids[DR_MOTOR_SLOT_COUNT] = {1u, 2u, 3u, 4u, 5u, 6u};
static dr_motor_t s_motors[DR_MOTOR_SLOT_COUNT];
static setup_slot_t s_setup[DR_MOTOR_SLOT_COUNT];
static uint8_t s_initialized;
#if SELF_CTRL_STANDBY_RETURN != 0
static dr_motion_owner_t s_motion_owner;

static dr_motor_service_result_t tx_result(bsp_can_result_t result)
{
    switch (result)
    {
    case BSP_CAN_OK: return DR_MOTOR_SERVICE_OK;
    case BSP_CAN_BUSY: return DR_MOTOR_SERVICE_TX_BUSY;
    case BSP_CAN_INVALID_ARGUMENT: return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    default: return DR_MOTOR_SERVICE_TX_FAILED;
    }
}
#endif

void DrMotorService_SetMotionOwner(dr_motion_owner_t owner)
{
#if SELF_CTRL_STANDBY_RETURN != 0
    s_motion_owner = owner;
#else
    (void)owner;
#endif
}
static uint8_t s_setup_started;
static uint8_t s_resend_used;
static uint8_t s_next_setup_slot;
static uint32_t s_setup_start_ms;
static uint32_t s_last_setup_tx_ms;
static uint32_t s_update_count;
static uint32_t s_rx_processed;
static uint32_t s_rx_unmapped;
static uint32_t s_setup_tx_failed;
static uint32_t s_last_error_poll_ms;
#if SELF_CTRL_STATIC_CALIBRATION != 0
#define STARTUP_QUERY_COUNT 6u
static dr_motor_info_t s_motor_info[3];
#else
#define STARTUP_QUERY_COUNT 3u
#endif
static dr_motor_angle_range_t s_ranges[STARTUP_QUERY_COUNT];
#if SELF_CTRL_STANDBY_RETURN != 0
static uint8_t s_range_step, s_range_waiting, s_range_index, s_range_pass, s_range_write_pending;
static const uint8_t s_range_slots[] = {5u, 0u, 1u
#if SELF_CTRL_STATIC_CALIBRATION != 0
    ,1u,2u,4u
#endif
};
static const float s_standby_angles[6] = {STANDBY_ANGLES};
static float s_range_expected[6];
static uint32_t s_range_sent_ms, s_range_failed_before, s_range_resume_count;
static uint8_t s_range_result, s_range_restore_attempts;
static const uint16_t s_range_keys[] = {
    DR_PARAM_KEY_ANGLE_LIMIT_ENABLE, DR_PARAM_KEY_ANGLE_MIN, DR_PARAM_KEY_ANGLE_MAX,
    DR_PARAM_KEY_RUNTIME_ANGLE_LIMIT_ENABLE, DR_PARAM_KEY_RUNTIME_ANGLE_MIN, DR_PARAM_KEY_RUNTIME_ANGLE_MAX
};

static uint16_t query_key(uint8_t step)
{
#if SELF_CTRL_STATIC_CALIBRATION != 0
    static const uint16_t keys[]={DR_PARAM_KEY_GEAR_RATIO,DR_PARAM_KEY_TORQUE_CONSTANT,
        DR_PARAM_KEY_CURRENT_LIMIT,DR_PARAM_KEY_TORQUE_LIMIT};
    if(s_range_index>=3u)return keys[step];
#endif
    return s_range_keys[step];
}

static uint8_t query_count(void)
{
#if SELF_CTRL_STATIC_CALIBRATION != 0
    if(s_range_index>=3u)return 4u;
#endif
    return 6u;
}

static void range_finish(uint8_t result, uint8_t error, uint32_t now)
{
    s_range_result = result;
    s_ranges[s_range_index].error = error;
    s_ranges[s_range_index].phase = 3u;
    s_range_sent_ms = now;
    s_motors[s_range_slots[s_range_index]].read_pending = s_motors[s_range_slots[s_range_index]].response_pending = 0u;
    /* Do not allow an old read request to follow the restore command. */
    BspCan_CancelPending();
}

static float range_value(const dr_motor_angle_range_t *r, uint8_t key)
{
    switch (key)
    {
    case 0: return (float)r->config_enabled;
    case 1: return r->config_min_deg;
    case 2: return r->config_max_deg;
    case 3: return (float)r->runtime_enabled;
    case 4: return r->runtime_min_deg;
    default: return r->runtime_max_deg;
    }
}

static void range_read_complete(uint32_t now)
{
    dr_motor_angle_range_t *r = &s_ranges[s_range_index];
    uint8_t i;
    if (r->min_deg > r->max_deg) { range_finish(2u, 2u, now); return; }
    if (s_range_index == 0u) { range_finish(1u, 0u, now); return; } /* J6 stays read-only. */
    if (s_range_pass != 0u)
    {
        for (i = 0u; i < 6u; ++i)
            if (fabsf(range_value(r, i) - s_range_expected[i]) > DR_STANDBY_RANGE_READBACK_TOLERANCE_DEG)
            { r->key = s_range_keys[i]; range_finish(2u, 7u, now); return; }
        range_finish(1u, 0u, now);
        return;
    }
    {
        const uint8_t slot = s_range_slots[s_range_index];
        const float center = s_standby_angles[slot];
        const float lo = center - DR_STANDBY_J12_HALF_RANGE_DEG;
        const float hi = center + DR_STANDBY_J12_HALF_RANGE_DEG;
        const dr_motor_t *motor = &s_motors[slot];
        if (!isfinite(lo) || !isfinite(hi) || lo >= hi ||
            fabsf(lo) >= DR_STANDBY_ENCODER_LIMIT_DEG || fabsf(hi) >= DR_STANDBY_ENCODER_LIMIT_DEG)
        { range_finish(2u, 2u, now); return; }
        /* The manufacturer requires the current output position inside the new range.
         * No wrapping/clamping or fabricated replacement angle is permitted. */
        if (motor->feedback_valid == 0u || !isfinite(motor->angle_deg) ||
            motor->angle_deg < lo || motor->angle_deg > hi)
        { range_finish(2u, 6u, now); return; }
        s_range_expected[0] = 1.0f; /* Config limit remains enabled. */
        s_range_expected[1] = s_range_expected[4] = lo;
        s_range_expected[2] = s_range_expected[5] = hi;
        s_range_expected[3] = (float)r->runtime_enabled; /* Preserve the runtime switch. */
        for (i = 0u; i < 6u; ++i)
            if (fabsf(range_value(r, i) - s_range_expected[i]) > DR_STANDBY_RANGE_READBACK_TOLERANCE_DEG)
                s_range_write_pending |= (uint8_t)(1u << i);
        if (s_range_write_pending == 0u) { range_finish(1u, 0u, now); return; }
    }
    s_range_step = 0u;
    r->phase = 7u;
}

static void update_range(uint32_t now)
{
    dr_parameter_response_t response;
    bsp_can_stats_t can;
    uint8_t i;
    dr_motor_t *motor = &s_motors[s_range_slots[s_range_index]];
    if (s_ranges[s_range_index].state != 0u) return;
    BspCan_GetStats(&can);
    if (s_ranges[s_range_index].phase == 0u)
    {
        bsp_can_result_t result;
        for (i = 0u; i < DR_MOTOR_SLOT_COUNT; ++i)
            if (s_setup[i].state != DR_SETUP_DONE) return;
        if (can.tx_in_flight != 0u || can.bus_off != 0u) return;
        result = DrMotor_SetFeedbackEnabled(motor, 0u);
        if (result == BSP_CAN_BUSY) return;
        if (result != BSP_CAN_OK) { range_finish(2u, 3u, now); return; }
        s_range_sent_ms = now;
        s_range_failed_before = can.tx_failed;
        s_ranges[s_range_index].phase = 1u;
        return;
    }
    if (s_ranges[s_range_index].phase == 1u)
    {
        if (can.tx_failed != s_range_failed_before) { range_finish(2u, 3u, now); return; }
        if ((uint32_t)(now - s_range_sent_ms) >= DR_PARAM_READ_WAIT_MS)
        { range_finish(2u, 4u, now); return; }
        if (can.tx_in_flight != 0u || (uint32_t)(now - s_range_sent_ms) < DR_PARAM_QUIET_MS ||
            DrMotor_FeedbackAge(motor, now) < DR_PARAM_QUIET_MS) return;
        motor->parameter_only = 1u;
        s_ranges[s_range_index].phase = 2u;
    }
    if (s_ranges[s_range_index].phase == 3u)
    {
        bsp_can_result_t result;
        if (can.tx_in_flight != 0u ||
            (uint32_t)(now - s_range_sent_ms) < DR_MOTOR_SERVICE_SETUP_STEP_INTERVAL_MS) return;
        result = DrMotor_SetFeedbackEnabled(motor, 1u);
        if (result == BSP_CAN_BUSY) return;
        ++s_range_restore_attempts;
        s_range_sent_ms = now;
        if (result == BSP_CAN_OK)
        {
            s_range_failed_before = can.tx_failed;
            s_ranges[s_range_index].phase = 4u;
        }
        else if (s_range_restore_attempts >= DR_MOTOR_SERVICE_SETUP_MAX_RETRIES)
        { s_ranges[s_range_index].state = 2u; s_ranges[s_range_index].error = 5u; motor->parameter_only = 0u; }
        return;
    }
    if (s_ranges[s_range_index].phase == 4u)
    {
        if (can.tx_in_flight != 0u) return;
        if (can.tx_failed != s_range_failed_before)
        {
            if (s_range_restore_attempts < DR_MOTOR_SERVICE_SETUP_MAX_RETRIES) s_ranges[s_range_index].phase = 3u;
            else { s_ranges[s_range_index].state = 2u; s_ranges[s_range_index].error = 5u; motor->parameter_only = 0u; }
            return;
        }
        if ((uint32_t)(now - s_range_sent_ms) < DR_PARAM_QUIET_MS) return;
        motor->read_pending = motor->response_pending = motor->parameter_only = 0u;
        s_range_resume_count = motor->feedback_count;
        s_range_sent_ms = now;
        s_ranges[s_range_index].phase = 5u;
        return;
    }
    if (s_ranges[s_range_index].phase == 5u)
    {
        if (motor->feedback_count != s_range_resume_count &&
            DrMotor_IsOnline(motor, now, DR_FEEDBACK_TIMEOUT_MS) != 0u)
        { s_ranges[s_range_index].state = s_range_result; s_ranges[s_range_index].phase = 6u; }
        else if ((uint32_t)(now - s_range_sent_ms) >= DR_PARAM_READ_WAIT_MS)
        { s_ranges[s_range_index].state = 2u; s_ranges[s_range_index].error = 5u; }
        return;
    }
    if (s_ranges[s_range_index].phase == 8u)
    {
        if (can.tx_failed != s_range_failed_before) { range_finish(2u, 3u, now); return; }
        if (can.tx_in_flight != 0u)
        {
            if ((uint32_t)(now - s_range_sent_ms) >= DR_STANDBY_SEGMENT_TIMEOUT_MS)
                range_finish(2u, 3u, now);
            return;
        }
        if ((uint32_t)(now - s_range_sent_ms) < DR_MOTOR_SERVICE_SETUP_STEP_INTERVAL_MS) return;
        s_ranges[s_range_index].write_mask |= (uint8_t)(1u << s_range_step);
        s_range_write_pending &= (uint8_t)~(1u << s_range_step);
        s_ranges[s_range_index].phase = 7u;
    }
    if (s_ranges[s_range_index].phase == 7u)
    {
        /* Raise each upper bound before moving its lower bound; flags last.
         * All writes are volatile. There is no save_config or motor-zero write. */
        static const uint8_t order[] = {2u, 1u, 5u, 4u, 0u, 3u};
        bsp_can_result_t result;
        if (s_range_write_pending == 0u)
        { s_ranges[s_range_index].phase = 9u; s_range_sent_ms = now; return; }
        if (can.tx_in_flight != 0u || can.bus_off != 0u) return;
        for (i = 0u; i < 6u; ++i)
            if ((s_range_write_pending & (1u << order[i])) != 0u) { s_range_step = order[i]; break; }
    s_ranges[s_range_index].key = query_key(s_range_step);
        result = DrMotor_WriteAngleRangeProperty(motor, s_ranges[s_range_index].key, s_range_expected[s_range_step]);
        if (result == BSP_CAN_BUSY) return;
        if (result != BSP_CAN_OK) { range_finish(2u, 3u, now); return; }
        s_range_sent_ms = now;
        s_range_failed_before = can.tx_failed;
        s_ranges[s_range_index].attempts = 1u;
        s_ranges[s_range_index].phase = 8u;
        return;
    }
    if (s_ranges[s_range_index].phase == 9u)
    {
        if ((uint32_t)(now - s_range_sent_ms) < DR_PARAM_QUIET_MS) return;
        motor->read_pending = motor->response_pending = 0u;
        s_range_step = s_range_waiting = 0u;
        s_range_pass = 1u;
        s_ranges[s_range_index].phase = 2u;
    }
    s_ranges[s_range_index].key = query_key(s_range_step);
    if (s_range_waiting != 0u)
    {
        if (DrMotor_TakeResponse(motor, &response) != 0u)
        {
#if SELF_CTRL_STATIC_CALIBRATION != 0
            if(s_range_index>=3u)
            {
                const float value=response.value_f32;
                /* Positive infinity explicitly means an unbounded limit, as in the manual.
                 * Gear ratio and torque constant must be finite and positive. */
                if(isnan(value) || value<0.0f || (s_range_step<2u && (!isfinite(value) || value==0.0f)))
                {range_finish(2u,2u,now);return;}
                s_motor_info[s_range_index-3u].values[s_range_step]=value;
                s_motor_info[s_range_index-3u].valid_mask|=(uint8_t)(1u<<s_range_step);
            }
            else
#endif
            {
            const uint8_t flag = s_range_step == 0u || s_range_step == 3u;
            if ((flag != 0u && response.value_u32 > 1u) ||
                (flag == 0u && (!isfinite(response.value_f32) ||
                 fabsf(response.value_f32) >= DR_STANDBY_ENCODER_LIMIT_DEG)))
            { range_finish(2u, 2u, now); return; }
            switch (s_range_step)
            {
            case 0: s_ranges[s_range_index].config_enabled = (uint8_t)response.value_u32; break;
            case 1: s_ranges[s_range_index].config_min_deg = response.value_f32; break;
            case 2: s_ranges[s_range_index].config_max_deg = response.value_f32; break;
            case 3: s_ranges[s_range_index].runtime_enabled = (uint8_t)response.value_u32; break;
            case 4: s_ranges[s_range_index].runtime_min_deg = response.value_f32; break;
            case 5: s_ranges[s_range_index].runtime_max_deg = response.value_f32; break;
            default: break;
            }
            }
            s_range_waiting = 0u;
            s_ranges[s_range_index].attempts = 0u;
            if (++s_range_step == query_count())
            {
#if SELF_CTRL_STATIC_CALIBRATION != 0
                if(s_range_index>=3u){range_finish(1u,0u,now);return;}
#endif
                s_ranges[s_range_index].min_deg = -DR_STANDBY_ENCODER_LIMIT_DEG;
                s_ranges[s_range_index].max_deg = DR_STANDBY_ENCODER_LIMIT_DEG;
                if (s_ranges[s_range_index].config_enabled != 0u)
                {
                    s_ranges[s_range_index].min_deg = s_ranges[s_range_index].config_min_deg;
                    s_ranges[s_range_index].max_deg = s_ranges[s_range_index].config_max_deg;
                }
                if (s_ranges[s_range_index].runtime_enabled != 0u)
                {
                    s_ranges[s_range_index].min_deg = fmaxf(s_ranges[s_range_index].min_deg, s_ranges[s_range_index].runtime_min_deg);
                    s_ranges[s_range_index].max_deg = fminf(s_ranges[s_range_index].max_deg, s_ranges[s_range_index].runtime_max_deg);
                }
                s_ranges[s_range_index].limited = s_ranges[s_range_index].config_enabled | s_ranges[s_range_index].runtime_enabled;
                range_read_complete(now);
                return;
            }
            s_ranges[s_range_index].key = query_key(s_range_step);
        }
        else if ((uint32_t)(now - s_range_sent_ms) < DR_PARAM_READ_WAIT_MS) return;
        else { range_finish(2u, 1u, now); return; }
    }
    if (can.tx_in_flight != 0u || can.bus_off != 0u) return;
    {
        const dr_param_type_t type = s_range_index<3u && (s_range_step == 0u || s_range_step == 3u) ?
            DR_PARAM_TYPE_UINT32 : DR_PARAM_TYPE_FLOAT32;
        const bsp_can_result_t result = DrMotor_ReadProperty(motor, s_ranges[s_range_index].key, type);
        if (result == BSP_CAN_BUSY) return;
        s_ranges[s_range_index].attempts = 1u;
        s_range_sent_ms = now;
        s_range_waiting = 1u;
        if (result != BSP_CAN_OK) range_finish(2u, 3u, now);
        /* No read replays: a late untagged reply must not become the next
         * key's value. Timeout aborts this entire batch, then restores stream. */
    }
}

#endif

void DrMotorService_GetJ6Range(dr_motor_angle_range_t *range)
{ if (range != NULL) { *range = s_ranges[0]; range->no_echo_replies = s_motors[5].no_echo_replies; } }

void DrMotorService_GetJ12Range(uint8_t slot, dr_motor_angle_range_t *range)
{
    if (range == NULL) return;
    *range = (dr_motor_angle_range_t){0};
    if (slot >= 2u) { range->state = 2u; range->error = 2u; return; }
    *range = s_ranges[slot + 1u];
    range->no_echo_replies = s_motors[slot].no_echo_replies;
}

void DrMotorService_GetMotorInfo(dr_motor_info_t info[3])
{
    uint8_t i;
    if(info==NULL)return;
    for(i=0u;i<3u;++i)
    {
#if SELF_CTRL_STATIC_CALIBRATION != 0
        info[i]=s_motor_info[i];info[i].can_id=(uint8_t)(s_range_slots[i+3u]+1u);
        info[i].state=s_ranges[i+3u].state;info[i].error=s_ranges[i+3u].error;
#else
        info[i]=(dr_motor_info_t){0};
#endif
    }
}

uint8_t DrMotorService_StartupQueriesFinished(void)
{
#if SELF_CTRL_STATIC_CALIBRATION != 0
    return s_range_index>=STARTUP_QUERY_COUNT;
#else
    return 1u;
#endif
}

void DrMotorService_CancelPending(void)
{ BspCan_CancelPending(); }

static int8_t slot_from_can_id(uint8_t can_id)
{
    uint8_t i;
    for (i = 0u; i < DR_MOTOR_SLOT_COUNT; ++i) if (s_can_ids[i] == can_id) return (int8_t)i;
    return -1;
}

dr_motor_service_result_t DrMotorService_Init(void)
{
    uint8_t i;
    if (s_initialized != 0u) return DR_MOTOR_SERVICE_OK;
    if (BspCan_Init() != BSP_CAN_OK) return DR_MOTOR_SERVICE_NOT_INITIALIZED;
    memset(s_setup, 0, sizeof(s_setup));
    for (i = 0u; i < DR_MOTOR_SLOT_COUNT; ++i) DrMotor_Init(&s_motors[i], s_can_ids[i]);
    s_initialized = 1u;
    return DR_MOTOR_SERVICE_OK;
}

static void process_rx(void)
{
    bsp_can_frame_t frame;
    uint32_t count = 0u;
    while ((count < DR_MOTOR_SERVICE_RX_DRAIN_MAX) && (BspCan_Pop(&frame) != 0u))
    {
        uint8_t node = 0u;
        uint8_t cmd = 0u;
        const uint8_t parse_ok = frame.id <= DR_CAN_STANDARD_ID_MAX && (DrProtocol_ParseStandardId((uint16_t)frame.id, &node, &cmd) == DR_PROTO_OK) ? 1u : 0u;
        const int8_t slot = (parse_ok != 0u) ? slot_from_can_id(node) : -1;
        (void)cmd;
        if (slot >= 0) DrMotor_HandleFrame(&s_motors[(uint8_t)slot], &frame, frame.rx_ms);
        else ++s_rx_unmapped;
        ++s_rx_processed;
        ++count;
    }
}

static void note_tx_failure(setup_slot_t *setup)
{
    ++s_setup_tx_failed;
    ++setup->retries;
    if (setup->retries > DR_MOTOR_SERVICE_SETUP_MAX_RETRIES)
        setup->state = DR_SETUP_UNVERIFIED;
}

static void update_setup_slot(uint8_t slot, uint32_t now_ms)
{
    bsp_can_stats_t can;
    dr_motor_t *motor = &s_motors[slot];
    setup_slot_t *setup = &s_setup[slot];

    setup->state = (dr_setup_state_t)DrSetupPolicy_StateFromPeriodic(
        (uint8_t)setup->state, motor->periodic_valid);
    if ((setup->state == DR_SETUP_DONE) || (setup->state == DR_SETUP_UNVERIFIED)) return;

    if (setup->state == DR_SETUP_VERIFY_WAIT)
    {
        uint8_t retries = setup->retries;
        /* Only observed periodic traffic proves the feedback stream is on.
         * A property reply uses the same CAN ID and proves no such thing. */
        const uint8_t timeout = ((uint32_t)(now_ms - setup->state_started_ms) >=
                                 DR_MOTOR_SERVICE_SETUP_FEEDBACK_WAIT_MS) ? 1u : 0u;
        setup->state = (dr_setup_state_t)DrSetupPolicy_StateAfterVerify(
            (uint8_t)setup->state, setup->retries, DR_MOTOR_SERVICE_SETUP_MAX_RETRIES,
            timeout, &retries);
        setup->retries = retries;
        if (setup->state != DR_SETUP_VERIFY_WAIT) setup->state_started_ms = now_ms;
        return;
    }

    if ((uint32_t)(now_ms - s_last_setup_tx_ms) < DR_MOTOR_SERVICE_SETUP_STEP_INTERVAL_MS) return;
    BspCan_GetStats(&can);
    if (can.tx_in_flight != 0u) return; /* A busy transport is not a setup failure. */
    s_last_setup_tx_ms = now_ms;
    switch (setup->state)
    {
    case DR_SETUP_IDLE:
        setup->state = DR_SETUP_SET_INTERVAL;
        break;
    case DR_SETUP_SET_INTERVAL:
        if (DrMotor_SendSetFeedbackInterval(motor, DR_FEEDBACK_PERIOD_MS) != 0u)
        {
            setup->state = DR_SETUP_ENABLE_FEEDBACK;
            setup->retries = 0u;
        }
        else note_tx_failure(setup);
        break;
    case DR_SETUP_ENABLE_FEEDBACK:
        if (DrMotor_SendEnableFeedback(motor) != 0u)
        {
            setup->state = DR_SETUP_VERIFY_WAIT;
            setup->state_started_ms = now_ms;
        }
        else note_tx_failure(setup);
        break;
    default:
        break;
    }
}

static void maybe_start_resend(void)
{
    uint8_t states[DR_MOTOR_SLOT_COUNT];
    uint8_t periodic[DR_MOTOR_SLOT_COUNT];
    uint8_t i;
    uint8_t missing;
    if (s_resend_used != 0u) return;
    for (i = 0u; i < DR_MOTOR_SLOT_COUNT; ++i)
    {
        states[i] = (uint8_t)s_setup[i].state;
        periodic[i] = s_motors[i].periodic_valid;
    }
    if (DrSetupPolicy_RoundSettled(states, DR_MOTOR_SLOT_COUNT) == 0u) return;
    missing = DrSetupPolicy_ComputeMissingMask(periodic, DR_MOTOR_SLOT_COUNT);
    s_resend_used = 1u;
    for (i = 0u; i < DR_MOTOR_SLOT_COUNT; ++i)
    {
        if ((missing & (uint8_t)(1u << i)) != 0u)
        {
            s_setup[i].state = DR_SETUP_SET_INTERVAL;
            s_setup[i].retries = 0u;
        }
    }
}

void DrMotorService_Update(uint32_t now_ms)
{
    uint8_t attempts;
    if (s_initialized == 0u) return;
    ++s_update_count;
    process_rx();
    if ((uint32_t)(now_ms - s_last_error_poll_ms) >= DR_MOTOR_SERVICE_ERROR_POLL_INTERVAL_MS)
    {
        BspCan_PollErrors();
        s_last_error_poll_ms = now_ms;
    }
#if SELF_CTRL_ENABLE_FEEDBACK_SETUP != 0u
    if (s_setup_started == 0u)
    {
        s_setup_start_ms = now_ms;
        s_setup_started = 1u;
        return;
    }
    if (DrSetupPolicy_InStartupDelay(now_ms, s_setup_start_ms,
                                     DR_MOTOR_SERVICE_SETUP_START_DELAY_MS) != 0u) return;
    for (attempts = 0u; attempts < DR_MOTOR_SLOT_COUNT; ++attempts)
    {
        const uint8_t slot = s_next_setup_slot;
        s_next_setup_slot = (uint8_t)((s_next_setup_slot + 1u) % DR_MOTOR_SLOT_COUNT);
        update_setup_slot(slot, now_ms);
    }
    maybe_start_resend();
#endif
#if SELF_CTRL_STANDBY_RETURN != 0
    if (s_range_index < STARTUP_QUERY_COUNT)
    {
        update_range(now_ms);
        if (s_ranges[s_range_index].state != 0u)
        {
            ++s_range_index;
            s_range_step = s_range_waiting = s_range_pass = s_range_write_pending = 0u;
            s_range_restore_attempts = 0u;
        }
    }
#endif
}

dr_motor_service_result_t DrMotorService_GetNativeState(dr_motor_service_slot_t slot,
                                                        uint32_t now_ms,
                                                        dr_motor_native_state_t *state)
{
    const dr_motor_t *motor;
    if (state == NULL) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    memset(state, 0, sizeof(*state));
    if ((unsigned)slot >= DR_MOTOR_SLOT_COUNT) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    if (s_initialized == 0u) return DR_MOTOR_SERVICE_NOT_INITIALIZED;
    motor = &s_motors[slot];
    state->can_id = motor->node_id;
    state->valid = motor->feedback_valid;
    state->online = DrMotor_IsOnline(motor, now_ms, DR_FEEDBACK_TIMEOUT_MS);
    state->angle_deg = motor->angle_deg;
    state->speed_rpm = motor->speed_rpm;
    state->torque_nm = motor->torque_nm;
    state->feedback_age_ms = DrMotor_FeedbackAge(motor, now_ms);
    state->feedback_count = motor->feedback_count;
    return DR_MOTOR_SERVICE_OK;
}

void DrMotorService_GetStatus(uint32_t now_ms, dr_motor_service_status_t *status)
{
    uint8_t i;
    if (status == NULL) return;
    memset(status, 0, sizeof(*status));
    status->initialized = s_initialized;
    status->setup_resend_used = s_resend_used;
    status->update_count = s_update_count;
    status->rx_processed = s_rx_processed;
    status->rx_unmapped = s_rx_unmapped;
    status->setup_tx_failed = s_setup_tx_failed;
    for (i = 0u; i < DR_MOTOR_SLOT_COUNT; ++i)
    {
        if (s_motors[i].feedback_valid != 0u) status->valid_mask |= (uint8_t)(1u << i);
        if (DrMotor_IsOnline(&s_motors[i], now_ms, DR_FEEDBACK_TIMEOUT_MS) != 0u)
            status->online_mask |= (uint8_t)(1u << i);
        if (s_setup[i].state == DR_SETUP_DONE) status->setup_done_mask |= (uint8_t)(1u << i);
        if (s_setup[i].state == DR_SETUP_UNVERIFIED)
            status->setup_unverified_mask |= (uint8_t)(1u << i);
    }
    BspCan_GetStats(&status->can);
}

uint8_t DrMotorService_GetExpectedCanId(dr_motor_service_slot_t slot)
{
    return ((unsigned)slot < DR_MOTOR_SLOT_COUNT) ? s_can_ids[slot] : 0u;
}

static dr_motor_service_result_t output_disabled(void)
{
    return DR_MOTOR_SERVICE_OUTPUT_DISABLED;
}

dr_motor_service_result_t DrMotorService_SendPosition(uint8_t slot, float position_deg)
{ (void)slot; (void)position_deg; return output_disabled(); }
dr_motor_service_result_t DrMotorService_SendSpeed(uint8_t slot, float speed_rpm)
{ (void)slot; (void)speed_rpm; return output_disabled(); }
dr_motor_service_result_t DrMotorService_SendTorque(uint8_t slot, float torque_nm)
{
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    const dr_gravity_controller_config_t *cfg = DrGravityControlUserConfig_Get();
    if (slot >= 6u || !isfinite(torque_nm) || cfg->configured != 1u ||
        fabsf(torque_nm) > cfg->active_limit_nm[slot]) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    if (s_initialized == 0u) return DR_MOTOR_SERVICE_NOT_INITIALIZED;
    if (s_motion_owner != DR_MOTION_OWNER_GRAVITY) return DR_MOTOR_SERVICE_WRONG_OWNER;
    return tx_result(DrMotor_SendTorque(&s_motors[slot], torque_nm));
#else
    (void)slot; (void)torque_nm; return output_disabled();
#endif
}

dr_motor_service_result_t DrMotorService_SendGravityPoints(uint8_t mask, uint8_t position_mode,
    const float angle_deg[6], const float native_nm[6])
{
#if SELF_CTRL_GRAVITY_OUTPUT != 0
    const dr_gravity_controller_config_t *cfg = DrGravityControlUserConfig_Get();
    uint8_t i, count = 0u, slots[2];
    float angles[2], torques[2];
    if (angle_deg == NULL || native_nm == NULL || position_mode > 1u ||
        cfg->configured != 1u || mask == 0u || (mask & 0xc0u) != 0u)
        return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    if (s_initialized == 0u) return DR_MOTOR_SERVICE_NOT_INITIALIZED;
    if (s_motion_owner != DR_MOTION_OWNER_GRAVITY) return DR_MOTOR_SERVICE_WRONG_OWNER;
    for (i = 0u; i < 6u; ++i)
    {
        if (!isfinite(native_nm[i]) || fabsf(native_nm[i]) > cfg->active_limit_nm[i] ||
            (position_mode != 0u && (!isfinite(angle_deg[i]) ||
                fabsf(angle_deg[i]) >= DR_STANDBY_ENCODER_LIMIT_DEG)))
            return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
        if ((mask & (1u << i)) == 0u) continue;
        if (count == 2u) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
        slots[count] = i; angles[count] = angle_deg[i]; torques[count++] = native_nm[i];
    }
    if (count != 2u) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    return tx_result(DrMotor_SendGravityPair(&s_motors[slots[0]], &s_motors[slots[1]],
        position_mode, angles, torques));
#else
    (void)mask; (void)position_mode; (void)angle_deg; (void)native_nm;
    return output_disabled();
#endif
}
dr_motor_service_result_t DrMotorService_SetRunMode(uint8_t slot, uint8_t mode)
{ (void)slot; (void)mode; return output_disabled(); }

dr_motor_service_result_t DrMotorService_SendStandbySegment(dr_motor_service_slot_t slot, uint32_t now_ms,
                                                            float angle_deg, float speed_rpm, float accel_rpm_s)
{
#if SELF_CTRL_STANDBY_RETURN != 0
    dr_motor_t *motor;
    if ((unsigned)slot >= DR_MOTOR_SLOT_COUNT) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    if (s_initialized == 0u) return DR_MOTOR_SERVICE_NOT_INITIALIZED;
    if (s_motion_owner != DR_MOTION_OWNER_POSITION) return DR_MOTOR_SERVICE_WRONG_OWNER;
    motor = &s_motors[slot];
    if (!isfinite(angle_deg) || !isfinite(speed_rpm) || !isfinite(accel_rpm_s) ||
        fabsf(angle_deg) >= DR_STANDBY_ENCODER_LIMIT_DEG ||
        fabsf(motor->angle_deg) >= DR_STANDBY_ENCODER_LIMIT_DEG ||
        fabsf(angle_deg - motor->angle_deg) > DR_STANDBY_SEGMENT_MAX_DEG ||
        speed_rpm <= 0.0f || speed_rpm > DR_STANDBY_SPEED_MAX_RPM ||
        accel_rpm_s <= 0.0f || accel_rpm_s > DR_STANDBY_ACCEL_RPM_S ||
        DrMotor_IsOnline(motor, now_ms, DR_FEEDBACK_TIMEOUT_MS) == 0u)
        return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    return tx_result(DrMotor_SendStandbyPosition(motor, angle_deg, speed_rpm, accel_rpm_s));
#else
    (void)slot; (void)now_ms; (void)angle_deg; (void)speed_rpm; (void)accel_rpm_s;
    return output_disabled();
#endif
}

dr_motor_service_result_t DrMotorService_StopStandbyAxis(dr_motor_service_slot_t slot)
{
#if SELF_CTRL_STANDBY_RETURN != 0
    if ((unsigned)slot >= DR_MOTOR_SLOT_COUNT) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    if (s_initialized == 0u) return DR_MOTOR_SERVICE_NOT_INITIALIZED;
    if (s_motion_owner == DR_MOTION_OWNER_NONE) return DR_MOTOR_SERVICE_WRONG_OWNER;
    return tx_result(DrMotor_SendEStop(&s_motors[slot]));
#else
    (void)slot;
    return output_disabled();
#endif
}

dr_motor_service_result_t DrMotorService_SendStandbyPoints(uint8_t mask, uint32_t now_ms,
                                                         const float angle_deg[6], const float speed_rpm[6])
{
#if SELF_CTRL_STANDBY_RETURN != 0
    uint8_t i, count = 0u, slots[2];
    if (mask == 0u || (mask & 0xc0u) != 0u ||
        angle_deg == NULL || speed_rpm == NULL) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    if (s_initialized == 0u) return DR_MOTOR_SERVICE_NOT_INITIALIZED;
    if (s_motion_owner != DR_MOTION_OWNER_POSITION) return DR_MOTOR_SERVICE_WRONG_OWNER;
    for (i = 0u; i < DR_MOTOR_SLOT_COUNT; ++i)
    {
        if ((mask & (1u << i)) == 0u) continue;
        if (count == 2u) return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
        slots[count++] = i;
        if (!isfinite(angle_deg[i]) || !isfinite(speed_rpm[i]) ||
            fabsf(angle_deg[i]) >= DR_STANDBY_ENCODER_LIMIT_DEG ||
            fabsf(speed_rpm[i]) > DR_STANDBY_SPEED_MAX_RPM ||
            DrMotor_IsOnline(&s_motors[i], now_ms, DR_FEEDBACK_TIMEOUT_MS) == 0u)
            return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
    }
    if (count == 2u)
    {
        const float angles[2] = {angle_deg[slots[0]], angle_deg[slots[1]]};
        const float speeds[2] = {speed_rpm[slots[0]], speed_rpm[slots[1]]};
        return tx_result(DrMotor_SendPositionPointPair(&s_motors[slots[0]], &s_motors[slots[1]], angles, speeds));
    }
    for (i = 0u; i < DR_MOTOR_SLOT_COUNT; ++i)
        if ((mask & (1u << i)) != 0u)
            return tx_result(DrMotor_SendPositionPoint(&s_motors[i], angle_deg[i], speed_rpm[i]));
    return DR_MOTOR_SERVICE_INVALID_ARGUMENT;
#else
    (void)mask; (void)now_ms; (void)angle_deg; (void)speed_rpm;
    return output_disabled();
#endif
}
