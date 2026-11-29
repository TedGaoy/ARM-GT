#include "dr_gravity_runtime.h"
#include "dr_arm_diagnostics_snapshot.h"
#include "dr_gravity_controller.h"
#include "dr_gravity_control_user_config.h"
#include "dr_gravity_trial_config.h"
#include "dr_mechanical_user_config.h"
#include "dr_motor_service.h"
#include "dr_runtime_user_config.h"
#include "dr_standby_limits.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static struct {
    dr_gravity_controller_t controller;
    dr_gravity_runtime_diagnostics_t diag;
    dr_gravity_target_t target;
    float hold_deg[6], native_nm[6];
    uint32_t hold_since, last_batch_ms, batch_started, tx_ok, tx_fail;
    uint32_t stop_started, stop_last_ms, stop_ok, stop_fail;
    uint8_t engaged, requested, holding, batch, pair, waiting, position_mode, position_dirty;
    uint8_t exit_position, stop_waiting, stop_slot, stop_attempts[6];
} s;
static const uint8_t pairs[3] = {0x06u, 0x09u, 0x30u};
static const float damping[6] = DR_GC_DAMPING;
static const float gravity_gain[6] = DR_GC_GRAVITY_GAINS;

void DrGravityRuntime_Init(void)
{
    memset(&s, 0, sizeof(s));
    memcpy(s.diag.gravity_gain,gravity_gain,sizeof(gravity_gain));
    s.requested = 1u; /* Explicit gravity delivery profile automatically enters. */
    DrGravityController_Init(&s.controller);
}
void DrGravityRuntime_Request(uint8_t enabled) { s.requested = enabled != 0u; }
uint8_t DrGravityRuntime_Engaged(void) { return s.engaged; }

static void capture(const dr_arm_diagnostics_snapshot_t *p)
{
    uint8_t i;
    for (i = 0u; i < 6u; ++i) s.hold_deg[i] = p->joint[i].angle_deg;
}

uint8_t DrGravityRuntime_PositionReady(void)
{ return s.engaged && s.diag.state==DR_GC_HOLD && !s.requested && !s.batch && !s.position_dirty; }
uint8_t DrGravityRuntime_State(void) {return (uint8_t)s.diag.state;}
uint8_t DrGravityRuntime_Position(const float native_deg[6])
{
    uint8_t i;
    if(!DrGravityRuntime_PositionReady())return 0;
    for(i=0;i<6u;++i)if(!isfinite(native_deg[i]) || fabsf(native_deg[i])>=DR_STANDBY_ENCODER_LIMIT_DEG)return 0;
    memcpy(s.hold_deg,native_deg,sizeof(s.hold_deg));s.position_dirty=1u;return 1;
}
void DrGravityRuntime_StopPosition(const dr_arm_diagnostics_snapshot_t *p)
{
    if(s.diag.state!=DR_GC_HOLD)return;
    DrMotorService_CancelPending();s.batch=s.waiting=0u;s.diag.pending_mask=0u;
    capture(p);s.position_dirty=1u;
}

static void fail(const dr_arm_diagnostics_snapshot_t *p, dr_gc_reason_t reason,
                 uint8_t joint, float value)
{
    if (s.diag.state == DR_GC_FAULT) return;
    s.diag.fault_reason = reason;
    s.diag.fault_joint = joint;
    s.diag.fault_value = value;
    s.diag.fault_ms = p->timestamp_ms;
    s.diag.state = DR_GC_FAULT;
    s.batch = s.waiting = 0u;
    s.diag.pending_mask = 0u;
    DrMotorService_CancelPending();
    s.stop_last_ms = p->timestamp_ms - DR_STANDBY_STOP_INTERVAL_MS;
}

static void stop_all(const dr_arm_diagnostics_snapshot_t *p)
{
    uint8_t i;
    if (s.stop_waiting != 0u)
    {
        if (p->can.tx_in_flight != 0u) return;
        if (p->can.tx_failed == s.stop_fail && p->can.tx_completed > s.stop_ok)
            s.diag.stop_sent_mask |= (uint8_t)(1u << s.stop_slot);
        else if (s.stop_attempts[s.stop_slot] >= DR_STANDBY_STOP_ATTEMPTS_MAX)
            s.diag.stop_failed_mask |= (uint8_t)(1u << s.stop_slot);
        s.stop_waiting = 0u;
        s.stop_last_ms = p->timestamp_ms;
    }
    if (p->can.tx_in_flight != 0u ||
        (uint32_t)(p->timestamp_ms-s.stop_last_ms) < DR_STANDBY_STOP_INTERVAL_MS) return;
    for (i = 0u; i < 6u; ++i)
    {
        dr_motor_service_result_t result;
        const uint8_t bit = (uint8_t)(1u << i);
        if (((s.diag.stop_sent_mask | s.diag.stop_failed_mask) & bit) != 0u) continue;
        result = DrMotorService_StopStandbyAxis((dr_motor_service_slot_t)i);
        s.diag.last_send_result = (uint8_t)result;
        s.stop_last_ms = p->timestamp_ms;
        if (result == DR_MOTOR_SERVICE_TX_BUSY) return;
        ++s.stop_attempts[i];
        if (result != DR_MOTOR_SERVICE_OK)
        {
            if (s.stop_attempts[i] >= DR_STANDBY_STOP_ATTEMPTS_MAX)
                s.diag.stop_failed_mask |= bit;
            return;
        }
        s.stop_slot = i; s.stop_waiting = 1u;
        s.stop_started = p->timestamp_ms;
        s.stop_ok = p->can.tx_completed; s.stop_fail = p->can.tx_failed;
        return;
    }
}

static void begin_exit(const dr_arm_diagnostics_snapshot_t *p,
                       dr_gc_reason_t reason, uint8_t feedback_ready)
{
    /* No old command may be resubmitted after the exit decision. Cancellation
     * remains visible in transport counters; it never completes a cycle. */
    DrMotorService_CancelPending();
    s.batch = s.waiting = 0u;
    s.diag.pending_mask = 0u;
    s.diag.exit_reason = reason;
    s.exit_position = feedback_ready;
    if (feedback_ready != 0u) capture(p);
    s.diag.state = DR_GC_EXIT;
    s.last_batch_ms = p->timestamp_ms - DR_GC_UPDATE_MS;
}

static uint8_t prepare(const dr_arm_diagnostics_snapshot_t *p)
{
    uint8_t i;
    dr_gravity_controller_input_t input = {0};
    dr_gravity_controller_output_t output;
    if (s.diag.state == DR_GC_CAPTURE || s.diag.state == DR_GC_HOLD)
    {
        if(s.diag.state == DR_GC_CAPTURE)capture(p);
        s.position_dirty=0u;
        memset(s.native_nm, 0, sizeof(s.native_nm));
        s.position_mode = 1u;
    }
    else if (s.diag.state == DR_GC_SWITCH)
    {
        /* The first torque-mode packet preserves the fully preloaded torque.
         * No zero command, reset, or second ramp is inserted at this handoff. */
        s.position_mode = 0u;
    }
    else
    {
        input.enable = s.diag.state != DR_GC_EXIT;
        input.ready = input.enable;
        input.dt_s = (float)DR_GC_UPDATE_MS * 0.001f;
        for (i = 0u; i < 6u; ++i)
        {
            if (input.enable != 0u)
            {
                dr_native_feedback_t raw = {
                    p->joint[i].angle_deg, p->joint[i].speed_rpm, p->joint[i].torque_nm
                };
                dr_joint_feedback_t joint;
                if (DrJointAdapter_FeedbackToSi(DrMechanicalUserConfig_Get(i), &raw, &joint) != DR_ADAPTER_OK)
                { fail(p, DR_GC_REASON_CONFIG, (uint8_t)(i+1u), 0.0f); return 0u; }
                input.compensation_nm[i] = gravity_gain[i] * s.target.observation.model_compensation_nm[i] -
                                           damping[i] * joint.velocity_rad_s;
                if (!isfinite(input.compensation_nm[i]))
                {
                    fail(p, DR_GC_REASON_NUMBER, (uint8_t)(i+1u), input.compensation_nm[i]);
                    s.diag.fault_field = 4u;
                    return 0u;
                }
            }
        }
        if (DrGravityController_Update(&s.controller, DrGravityControlUserConfig_Get(),
                                        &input, &output) == 0u)
        { fail(p, DR_GC_REASON_NUMBER, 0u, 0.0f); return 0u; }
        s.diag.clamp_mask = output.clamp_mask;
        s.diag.rate_mask = output.rate_mask;
        for (i = 0u; i < 6u; ++i)
            if (DrJointAdapter_TorqueToNative(DrMechanicalUserConfig_Get(i),
                    output.torque_nm[i], &s.native_nm[i]) != DR_ADAPTER_OK)
            { fail(p, DR_GC_REASON_CONFIG, (uint8_t)(i+1u), output.torque_nm[i]); return 0u; }
        s.position_mode = s.diag.state == DR_GC_PRELOAD ||
            (s.diag.state == DR_GC_EXIT && s.exit_position != 0u);
    }
    memcpy(s.diag.command_native_nm, s.native_nm, sizeof(s.native_nm));
    s.batch = 1u; s.pair = s.waiting = 0u;
    s.diag.sent_mask = 0u;
    ++s.diag.cycles_requested;
    s.batch_started = s.last_batch_ms = p->timestamp_ms;
    return 1u;
}

static void finish_batch(const dr_arm_diagnostics_snapshot_t *p)
{
    s.batch = 0u;
    ++s.diag.cycles_completed;
    if (s.diag.state == DR_GC_PRELOAD && s.controller.state == DR_GRAVITY_ACTIVE)
        s.diag.state = DR_GC_SWITCH;
    else if (s.diag.state == DR_GC_SWITCH)
        s.diag.state = DR_GC_ACTIVE;
    else if (s.diag.state == DR_GC_CAPTURE)
    {
        s.diag.state = DR_GC_HOLD;
        s.hold_since = p->timestamp_ms; s.holding = 1u;
    }
    else if (s.diag.state == DR_GC_EXIT && s.controller.state == DR_GRAVITY_ZERO_CONFIRM)
    {
        /* All six zero requests have completed CAN transmission. This is
         * neither a measured zero-torque claim nor position-arrival proof. */
        DrGravityController_ConfirmZeroSent(&s.controller);
        s.diag.state = s.position_mode != 0u ? DR_GC_HOLD : DR_GC_CAPTURE;
        s.hold_since = p->timestamp_ms; s.holding = 1u;
    }
}

static void transmit(const dr_arm_diagnostics_snapshot_t *p)
{
    dr_motor_service_result_t result;
    uint8_t mask;
    if (s.batch == 0u) return;
    if ((uint32_t)(p->timestamp_ms-s.batch_started) >= DR_CAN_TX_WAIT_MS)
    { fail(p, DR_GC_REASON_SEND, 0u, (float)DR_MOTOR_SERVICE_TX_BUSY); return; }
    mask = pairs[s.pair];
    if (s.waiting != 0u)
    {
        if (p->can.tx_failed != s.tx_fail)
        { fail(p, DR_GC_REASON_SEND, 0u, (float)p->can.first_fail_id); return; }
        if (p->can.tx_in_flight != 0u || (uint32_t)(p->can.tx_completed-s.tx_ok) < 2u) return;
        s.waiting = 0u;
        s.diag.sent_mask |= mask;
        s.diag.pending_mask = 0u;
        if (s.position_mode != 0u) s.diag.can_torque_mask &= (uint8_t)~mask;
        else s.diag.can_torque_mask |= mask;
        if (++s.pair == 3u) { finish_batch(p); return; }
        mask = pairs[s.pair];
    }
    if (p->can.tx_in_flight != 0u) return;
    result = DrMotorService_SendGravityPoints(mask, s.position_mode, s.hold_deg, s.native_nm);
    s.diag.last_send_result = (uint8_t)result;
    if (result == DR_MOTOR_SERVICE_TX_BUSY) return;
    if (result != DR_MOTOR_SERVICE_OK)
    { fail(p, DR_GC_REASON_SEND, 0u, (float)result); return; }
    s.tx_ok = p->can.tx_completed; s.tx_fail = p->can.tx_failed;
    s.waiting = 1u; s.diag.pending_mask = mask;
}

static void publish(dr_arm_diagnostics_snapshot_t *p)
{
    s.diag.requested = s.requested;
    p->gravity = s.diag;
    if (s.engaged == 0u) return;
    p->position_hold_mask = 0u;
    p->active_axis_mask = 0x3fu;
    switch (s.diag.state)
    {
    case DR_GC_PRELOAD: case DR_GC_SWITCH:
        p->control_mode = DR_ARM_CTRL_GRAVITY_PRELOAD; break;
    case DR_GC_ACTIVE:
        p->control_mode = DR_ARM_CTRL_GRAVITY_ACTIVE; break;
    case DR_GC_EXIT: case DR_GC_CAPTURE:
        p->control_mode = DR_ARM_CTRL_GRAVITY_EXIT; break;
    case DR_GC_HOLD:
        p->control_mode = DR_ARM_CTRL_GRAVITY_HOLD;
        p->active_axis_mask = 0u;
        if ((p->valid_mask & p->online_mask & p->setup_done_mask) == 0x3fu)
            p->position_hold_mask = 0x3fu;
        break;
    default:
        p->control_mode = DR_ARM_CTRL_GRAVITY_FAULT;
        p->active_axis_mask = 0u; p->stop_axis_mask = 0x3fu;
        p->stop_can_ok_mask = s.diag.stop_sent_mask;
        break;
    }
}

void DrGravityRuntime_Update(dr_arm_diagnostics_snapshot_t *p)
{
    uint8_t i, ready, feedback_ready, target_available;
    if (p == NULL) return;
    target_available = DrGravityTarget_Read(&s.target);
    feedback_ready = (p->valid_mask & p->online_mask & p->setup_done_mask) == 0x3fu;
    ready = target_available != 0u && s.target.observation.result == DR_MODEL_OBSERVE_OK &&
        s.target.observation.position_mask == 0x3fu &&
        (uint32_t)(p->timestamp_ms-s.target.source_ms) <= DR_GC_MODEL_MAX_AGE_MS &&
        DrMechanicalUserConfig_TorqueReadyMask() == 0x3fu && p->model_ready != 0u;
    if (target_available != 0u)
    {
        s.diag.model_age_ms = p->timestamp_ms-s.target.source_ms;
        p->model_observer = s.target.observation;
        p->model_compute_us = s.target.compute_us;
        p->model_compute_max_us = s.target.max_compute_us;
        p->telemetry_stack_free_bytes = s.target.stack_free_bytes;
        p->model_timing_valid = s.target.timing_valid;
        if (ready != 0u) memcpy(s.diag.model_nm, s.target.observation.model_compensation_nm, sizeof(s.diag.model_nm));
    }
    if (s.engaged == 0u)
    {
        if (p->control_mode != DR_ARM_CTRL_STANDBY_HOLD || s.requested == 0u ||
            ready == 0u || feedback_ready == 0u || p->can.tx_in_flight != 0u)
            s.holding = 0u;
        else if (s.holding == 0u) { s.holding = 1u; s.hold_since = p->timestamp_ms; }
        else if ((uint32_t)(p->timestamp_ms-s.hold_since) >= DR_GC_HOLD_BEFORE_MS)
        {
            s.engaged = 1u;
            DrMotorService_SetMotionOwner(DR_MOTION_OWNER_GRAVITY);
            capture(p);
            s.diag.state = DR_GC_PRELOAD;
            s.last_batch_ms = p->timestamp_ms - DR_GC_UPDATE_MS;
        }
        if (s.engaged == 0u) { publish(p); return; }
    }
    if (p->can.bus_off != 0u) fail(p, DR_GC_REASON_BUS_OFF, 0u, 0.0f);
    for (i = 0u; i < 6u && s.diag.state != DR_GC_FAULT; ++i)
    {
        const dr_motor_native_state_t *j = &p->joint[i];
        if (j->can_id != DrMotorService_GetExpectedCanId((dr_motor_service_slot_t)i))
            fail(p, DR_GC_REASON_CONFIG, (uint8_t)(i+1u), (float)j->can_id);
        else if (!isfinite(j->angle_deg) || !isfinite(j->speed_rpm) || !isfinite(j->torque_nm))
        {
            const uint8_t field = !isfinite(j->angle_deg) ? 1u : (!isfinite(j->speed_rpm) ? 2u : 3u);
            const float value = field == 1u ? j->angle_deg : (field == 2u ? j->speed_rpm : j->torque_nm);
            fail(p, DR_GC_REASON_NUMBER, (uint8_t)(i+1u), value);
            s.diag.fault_field = field;
        }
    }
    if (s.diag.state == DR_GC_FAULT) { stop_all(p); publish(p); return; }
    if (s.diag.state == DR_GC_PRELOAD || s.diag.state == DR_GC_SWITCH || s.diag.state == DR_GC_ACTIVE)
    {
        if (s.requested == 0u || feedback_ready == 0u || ready == 0u)
            begin_exit(p, s.requested == 0u ? DR_GC_REASON_REQUEST :
                (feedback_ready == 0u ? DR_GC_REASON_FEEDBACK : DR_GC_REASON_MODEL), feedback_ready);
    }
    if (s.diag.state == DR_GC_HOLD)
    {
        if (s.requested != 0u && feedback_ready != 0u && ready != 0u)
        {
            if (s.holding == 0u) { s.holding = 1u; s.hold_since = p->timestamp_ms; }
            if ((uint32_t)(p->timestamp_ms-s.hold_since) >= DR_GC_HOLD_BEFORE_MS)
            {
                capture(p); s.diag.state = DR_GC_PRELOAD;
                s.last_batch_ms = p->timestamp_ms - DR_GC_UPDATE_MS;
            }
        }
        else s.holding = 0u;
    }
    if (s.diag.state == DR_GC_CAPTURE && feedback_ready == 0u) { publish(p); return; }
    if ((s.diag.state != DR_GC_HOLD || s.position_dirty) && s.batch == 0u && p->can.tx_in_flight == 0u &&
        (uint32_t)(p->timestamp_ms-s.last_batch_ms) >= DR_GC_UPDATE_MS)
        (void)prepare(p);
    if (s.diag.state != DR_GC_FAULT) transmit(p);
    if (s.diag.state == DR_GC_FAULT) stop_all(p);
    publish(p);
}

